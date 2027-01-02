// netmon : 100BASE-FX ネットワークノード (RasPico SHIBAKI Board, SFP0)
//
// このファイルの役割
//   ハードウェア (PIO / DMA / 割り込み / LED / USB) の初期化とメインループ。
//   受信の取り出しは rxring.h、プロトコル処理は net.h、画面の内容は ui.h と web.h、
//   GPS は gps.h にある。
//
// 処理の流れ (コア0)
//   受信: PIO(fx_sample) -> DMA -> ring[] -> rx_poll() -> rx_frame() -> net_handle()
//   送信: net_handle()/net_poll() -> txframe[] -> tx_encode() -> txbuf[] -> DMA -> PIO(fx_tx)
//   コア1 は SFP の I2C 読み出しだけを行う (sfp_i2c.h)。
//
// GPS の接続: TXD -> GPIO17 (J7-6), 1PPS -> GPIO18 (J7-4), GND J7-7, 3V3 J7-10
//             RXD <- GPIO16 (J7-8)。u-center から設定を変えるときだけ必要
// USB シリアルのキー: 's' = 今すぐ NTP 同期, 'g' = GPS ページ切り替え
//
// 改造するときの注意
//   受信バッファは約 1.4ms 分。処理がそれ以上止まると、届いたフレームを失う。
//   待ち時間のある処理は少しずつ進めるか、コア1 に移すこと。
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/uart.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/structs/bus_ctrl.h"
#include "netmon.pio.h"
#include "tusb.h"
// net.h などのログ (NET_LOG) を、画面のログ欄へ出すための差し替え。
// net.h / ui.h を include する前に定義しておく必要がある。
static void log_add(const char *fmt, ...);
#define NET_LOG(...) log_add(__VA_ARGS__)
#include "ui.h"
#include "sfp_i2c.h"
#include "pps.h"

// ---- クロックとピン ----
// 1 ビット = 8ns (125Mbaud) を 3 クロックで扱うため 125MHz x 3 = 375MHz。
// 変更すると PIO のタイミングと codec.h の「3 サンプル/ビット」も直す必要がある。
#define SYS_KHZ     375000
#define PIN_RXD     10
#define PIN_TXD     11
#define PIN_RXLOS   15
#define PIN_TXFLT   14
#define PIN_GPS_TX  16                      // GPS の RXD へ。書き込みを許可中だけ出力
#define PIN_GPS_RX  17
#define PIN_GPS_PPS 18
#define PIN_LED_PPS 22                      // 基板 LED1: 1PPS (時刻同期中)
#define PIN_LED_ACK 26                      // 基板 LED2: 応答の送信 / サーバからの返事
#define PIN_LED_ERR 27                      // 基板 LED3: エラー

// ---- 受信リングバッファ ----
// 64KB = 約 1.4ms 分。サイズは 2 のべき乗にすること。
// DMA のリング機能は 32KB までなので使わず、終わりまで書いたら別の DMA チャネルが
// 書き込み先を先頭に戻す方式にしている (capture_start)。
#define RING_BITS   16
#define RING_BYTES  (1u << RING_BITS)
#define RING_MASK   (RING_BYTES - 1)
#define RING_WORDS  (RING_BYTES / 4)

static uint8_t ring[RING_BYTES] __attribute__((aligned(4)));
static uint8_t *const ring_start = ring;    // dma_ctrl が書き戻す値
// 使用する DMA チャネル: 受信, 受信の再起動, 送信, CRC 計算
static int dma_rx, dma_ctrl, dma_tx, dma_crc;
// 送信フレーム (FCS なし) と、それを符号化したビット列。
// 最大長 1514 バイトの符号化後は 478 ワードなので 520 で足りる。
static uint8_t txframe[1600];
static uint32_t txbuf[520];

// 受信サンプリングを開始する。以後 CPU は関与せず、ring[] に書き続ける。
// dma_rx は ring[] の終わりまで書くと止まり、dma_ctrl が起動される。dma_ctrl は
// dma_rx の書き込み先を先頭に戻し、同時に再開させる (転送回数は自動で元に戻る)。
// その間のサンプルは PIO の FIFO (約 0.7us 分) にたまるので失われない。
static void capture_start(PIO pio, uint sm) {
    uint off = pio_add_program(pio, &fx_sample_program);
    pio_sm_config c = fx_sample_program_get_default_config(off);
    sm_config_set_in_pins(&c, PIN_RXD);
    sm_config_set_in_shift(&c, true, true, 32);     // 最初のサンプルが bit0
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(pio, sm, off, &c);

    dma_channel_config d = dma_channel_get_default_config(dma_rx);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, pio_get_dreq(pio, sm, false));
    channel_config_set_chain_to(&d, dma_ctrl);
    channel_config_set_high_priority(&d, true);

    dma_channel_config k = dma_channel_get_default_config(dma_ctrl);
    channel_config_set_transfer_data_size(&k, DMA_SIZE_32);
    channel_config_set_read_increment(&k, false);
    channel_config_set_write_increment(&k, false);
    channel_config_set_high_priority(&k, true);
    dma_channel_configure(dma_ctrl, &k,
        &dma_hw->ch[dma_rx].al2_write_addr_trig, &ring_start, 1, false);

    dma_channel_configure(dma_rx, &d, ring, &pio->rxf[sm], RING_WORDS, true);
    pio_sm_set_enabled(pio, sm, true);
}

// 送信を開始する。FIFO が空の間は PIO が自動でアイドル信号を出すので、
// フレームを送るときだけ DMA で txbuf[] を流し込めばよい。
static void tx_start(PIO pio, uint sm) {
    uint off = pio_add_program(pio, &fx_tx_program);
    pio_sm_config c = fx_tx_program_get_default_config(off);
    sm_config_set_sideset_pins(&c, PIN_TXD);
    sm_config_set_out_shift(&c, false, false, 32);  // 上位ビットから送信
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    pio_gpio_init(pio, PIN_TXD);
    gpio_set_drive_strength(PIN_TXD, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_TXD, GPIO_SLEW_RATE_FAST);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_TXD, 1, true);
    pio_sm_init(pio, sm, off, &c);
    pio_sm_exec(pio, sm, pio_encode_mov_not(pio_x, pio_null));      // X = 全ビット 1 (アイドル)

    dma_channel_config d = dma_channel_get_default_config(dma_tx);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_dreq(&d, pio_get_dreq(pio, sm, true));
    dma_channel_configure(dma_tx, &d, &pio->txf[sm], txbuf, 0, false);
    pio_sm_set_enabled(pio, sm, true);
}

// ---------------- フレームの取り出し (rxring.h) に渡すもの
// DMA が次に書き込む位置 (ワード)
static inline uint32_t ring_wr(void) {
    return ((dma_hw->ch[dma_rx].write_addr - (uint32_t)ring) & RING_MASK) / 4;
}

static inline uint32_t ring32(uint32_t i) {
    return ((const volatile uint32_t *)ring)[i & (RING_WORDS - 1)];
}

// 書き込み位置とその時刻を、間に割り込みが入らないように読む
static uint32_t ring_mark(uint64_t *us) {
    uint32_t save = save_and_disable_interrupts();
    uint32_t wr = ring_wr();
    *us = time_us_64();
    restore_interrupts(save);
    return wr;
}

#include "rxring.h"

// DMA スニファによる CRC-32 計算 (他のサンプルと同じ設定)。
// データを dummy に空転送し、その間にハードウェアが CRC を計算する。
static uint32_t __not_in_flash_func(crc32_dma)(const uint8_t *p, size_t n) {
    static uint8_t dummy;
    dma_channel_config c = dma_channel_get_default_config(dma_crc);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_sniff_enable(&c, true);
    dma_sniffer_enable(dma_crc, 1, true);       // モード 1: CRC-32 (ビット反転入力)
    hw_set_bits(&dma_hw->sniff_ctrl,
                DMA_SNIFF_CTRL_OUT_INV_BITS | DMA_SNIFF_CTRL_OUT_REV_BITS);
    dma_hw->sniff_data = 0xffffffff;
    dma_channel_configure(dma_crc, &c, &dummy, p, n, true);
    dma_channel_wait_for_finish_blocking(dma_crc);
    return dma_hw->sniff_data;
}

// 統計用: 送信したバイト数 (プリアンブル 8 + 本体 + FCS 4) とフレーム数
static uint32_t tx_bytes, tx_count;

// txframe[] の n バイトを送信する (FCS は tx_encode() が付ける)。
// 前の送信が終わるまで待つので、txbuf[] を壊すことはない。
static void send_frame(int n) {
    dma_channel_wait_for_finish_blocking(dma_tx);
    int words = tx_encode(txbuf, txframe, n);
    dma_channel_transfer_from_buffer_now(dma_tx, txbuf, words);
    tx_bytes += 8 + n + 4;
    tx_count++;
}

// 画面と Web ページに出す値。1 秒ごとにメインループで更新する。
static ui_t ui;
#include "web.h"

// 画面のログ欄に 1 行追加する (printf と同じ書式)。
// 時刻が分かっていれば時刻を、なければ起動からの秒数を行頭に付ける。
static void log_add(const char *fmt, ...) {
    char *d = ui_log[ui_log_pos];
    uint64_t now = time_us_64();
    int n;
    if (net.synced || gps_state(now)) {
        char t[32];
        int64_t u;
        clock_get(now, &u);
        time_str(t, sizeof t, u);
        t[19] = 0;
        n = snprintf(d, sizeof ui_log[0], "%s ", t + 11);
    } else {
        n = snprintf(d, sizeof ui_log[0], "+%6lus ", (unsigned long)(now / 1000000));
    }
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(d + n, sizeof ui_log[0] - n, fmt, ap);
    va_end(ap);
    ui_log_pos = (ui_log_pos + 1) % LOG_LINES;
}

// 画面を止まらずに送る。1 回の呼び出しでは「1 行の整形」か「最大 64 バイトの送信」
// のどちらかだけを行い、USB の空きがなければ何もせず戻る。
static int ui_row = -1;                     // 描画中の行。-1 = 描画なし
static int ui_page;                         // 0 = メイン, 1 = GPS ('g' キー)

static void screen_task(void) {
    static char line[192];
    static int len, pos;
    if (pos >= len) {
        if (ui_row < 0) return;
        len = ui_page ? ui_gps_line(ui_row, line, sizeof line, time_us_64())
                      : ui_line(ui_row, line, sizeof line, &ui, time_us_64());
        pos = 0;
        if (len == 0) { ui_row = -1; return; }
        ui_row++;
        return;                             // 送信は次の呼び出しから
    }
    int n = len - pos;
    if (n > 64) n = 64;
    if (tud_cdc_write_available() < (uint32_t)n) return;
    stdio_put_string(line + pos, n, false, false);
    pos += n;
}

// ---------------- 1PPS LED
// 同期した時計の「次の秒の変わり目」にアラームを 1 つ予約し、鳴ったら点灯する。
// 点灯後に pps_armed を戻すと、メインループが次の秒を予約する。
static volatile bool pps_armed;

static int64_t pps_off(alarm_id_t id, void *arg) {
    gpio_put(PIN_LED_PPS, 0);
    return 0;
}

static int64_t pps_on(alarm_id_t id, void *arg) {
    gpio_put(PIN_LED_PPS, 1);
    add_alarm_in_ms(100, pps_off, NULL, true);
    pps_armed = false;
    return 0;
}

static void pps_task(uint64_t now_us) {
    int64_t utc;
    if (pps_armed || !clock_get(now_us, &utc)) return;
    uint64_t at = now_us + (1000000 - utc % 1000000);
    if (at - now_us < 2000) at += 1000000;  // 近すぎる場合は次の秒へ
    pps_armed = true;
    add_alarm_at(from_us_since_boot(at), pps_on, NULL, true);
}

// ---------------- GPS
// GPS の処理。メインループから毎回呼ぶ。
// 1PPS の反映、NMEA の受信、通信速度の自動判別を行う。
static void gps_task(void) {
    static const uint32_t bauds[] = { 9600, 38400, 115200, 57600, 19200 };
    static int baud, tx_on;
    static uint64_t changed, hold_until;

    // RMC は直前の 1PPS と組にするので、必ず UART より先に 1PPS を読む
    int64_t edge;
    while (pps_read(&edge)) gps_pps(edge);

    while (uart_is_readable(uart0)) {
        uint8_t c = uart_getc(uart0);
        gt_put(c, time_us_64() / 1000);     // TCP で中継する (gps_tcp.h)
        gps_rx(c, time_us_64());
    }
    // 正しいデータがしばらく来なければ、次の通信速度を試す。
    // 時刻は必ず解析の「後」に取ること。last_ok より古い時刻を使うと、
    // 符号なしの引き算が桁あふれして、受信中でも速度が切り替わってしまう。
    uint64_t t = time_us_64();
    uint64_t limit = gps.sentences && !gt.allow ? 10000000 : 3000000;
    if (gps_baud_wrong(t, limit) && t - changed > 3000000) {
        changed = t;
        baud = (baud + 1) % 5;
        uart_set_baudrate(uart0, bauds[baud]);
        gps.baud = bauds[baud];
        gps.junk = 0;
    }

    // u-center から届いた設定を GPS に送る (Web 画面で許可されている間だけ)。
    // 許可がない間はピンを出力にしないので、GPS には何も届かない。
    if (gt.allow) {
        hold_until = t + 5000000;
        if (!tx_on) {
            tx_on = 1;
            gpio_set_function(PIN_GPS_TX, GPIO_FUNC_UART);
        }
        uint8_t c;
        // 速度を探している間は送らずに待つ
        while (!gps_baud_wrong(t, 2000000) && uart_is_writable(uart0) && gt_get(&c))
            uart_get_hw(uart0)->dr = c;
    } else if (tx_on && !(uart_get_hw(uart0)->fr & UART_UARTFR_BUSY_BITS)) {
        tx_on = 0;
        gpio_set_function(PIN_GPS_TX, GPIO_FUNC_SIO);           // 入力 (プルアップ) に戻す
    }
    gps.hold = t < hold_until;
}

// グラフ用の履歴を 1 つ進め、最後に新しい値を入れる
static void history_push(uint32_t *h, uint32_t v) {
    memmove(h, h + 1, (HIST_LEN - 1) * sizeof *h);
    h[HIST_LEN - 1] = v;
}

int main(void) {
    // ---- クロック。電圧を上げて安定してから周波数を上げる ----
    vreg_set_voltage(VREG_VOLTAGE_1_30);
    sleep_ms(10);
    set_sys_clock_khz(SYS_KHZ, true);
    stdio_init_all();
    codec_init();

    gpio_init(PIN_RXD);
    gpio_init(PIN_RXLOS);
    gpio_init(PIN_TXFLT);
    for (const uint8_t *p = (const uint8_t[]){PIN_LED_PPS, PIN_LED_ACK, PIN_LED_ERR, 0}; *p; p++) {
        gpio_init(*p);
        gpio_set_dir(*p, GPIO_OUT);
    }

    // DMA を CPU より優先し、受信データの取りこぼしを防ぐ
    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS |
                            BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    dma_rx = dma_claim_unused_channel(true);
    dma_ctrl = dma_claim_unused_channel(true);
    dma_tx = dma_claim_unused_channel(true);
    dma_crc = dma_claim_unused_channel(true);

    // 起動時の自己テスト。ソフト計算と一致したときだけ DMA の CRC を使う
    static const uint8_t test[61] = "SHIBAKI";
    bool crc_hw = crc32_dma(test, 61) == eth_crc32_sw(test, 61);
    if (crc_hw) eth_crc32 = crc32_dma;

    // ステートマシン: 0 = 送信, 1 = 受信サンプリング
    PIO pio = pio0;
    tx_start(pio, 0);
    capture_start(pio, 1);
    sleep_ms(100);

    // ---- 統計とタイマー ----
    // trig: 終端まで復号, good/bad: FCS の正否, drop: 途中でやめた数
    // gaps: 連番の抜けから数えた ping のロス
    // us: フレーム検出から送信開始までの時間
    uint32_t trig = 0, good = 0, bad = 0, arp = 0, icmp = 0, drop = 0, us = 0, us_max = 0, gaps = 0;
    uint32_t rx_bytes = 0;                      // プリアンブルから FCS まで
    bool link = false;
    uint64_t next_poll = 0, next_key = 0, next_clock = 0, shown_sec = 0;
    uint32_t rx_frames = 0, tx_prev = 0;
    bool connected = false;
    static uint32_t ntp_hist[60];
    int ntp_pos = 0;
    uint64_t count_from = 0;                    // カウンタを数え始めた時刻
    uint32_t last = time_us_32();
    absolute_time_t next = make_timeout_time_ms(1000), led_off = get_absolute_time();
    absolute_time_t err_off = get_absolute_time();
    uint32_t seen_bad = 0, seen_dhcp = 0;
    uint64_t seen_sync = 0;
    sfp_start();                            // コア1 で動く

    // GPS の UART と 1PPS
    uart_init(uart0, 9600);
    gps.baud = 9600;
    gpio_set_function(PIN_GPS_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_GPS_RX);
    gpio_init(PIN_GPS_TX);                  // 許可されるまでは入力 (プルアップ) のまま
    gpio_pull_up(PIN_GPS_TX);
    gpio_init(PIN_GPS_PPS);
    gpio_pull_down(PIN_GPS_PPS);
    pps_start(PIN_GPS_PPS);
    // Web ページの中身を作る関数を net.h に登録する
    web_body = web_page;
    rx_resync();                            // 受信の走査を開始

    while (true) {
        // RX_LOS: High = 光が来ていない
        bool los = gpio_get(PIN_RXLOS);

        // ======== 受信と応答 ========
        if (los) {
            rx_resync();                            // 復帰したら最初から探し直す
        } else {
            uint64_t rx_us;
            int r = rx_poll(&rx_us);
            uint32_t t0 = (uint32_t)rx_us;
            if (r == RX_END) {
                const uint8_t *f;
                int len = rx_frame(&rx.d, &f), type = 0;
                trig++;
                if (len) {
                    good++;
                    rx_bytes += 8 + len + 4;
                    int n = net_handle(f, len, txframe, &type, rx_us);
                    if (type == 2) {
                        // ping の連番が抜けたら、その間に Pico が何を受信したかを記録する。
                        // すべて 0 で遅れも小さければ、Pico に届く前に失われている。
                        static uint32_t d0, l0, m0, b0;
                        if (net.ping_gap) {
                            gaps += net.ping_gap;
                            log_add("ping gap %u: skip+%u late+%u miss+%u ng+%u lag %uus",
                                    (unsigned)net.ping_gap, (unsigned)(drop - d0),
                                    (unsigned)(rxr.lost - l0), (unsigned)(rxr.miss - m0),
                                    (unsigned)(bad - b0), (unsigned)rxr.lag_ping);
                        }
                        d0 = drop; l0 = rxr.lost; m0 = rxr.miss; b0 = bad;
                        rxr.lag_ping = 0;
                    }
                    if (n) {
                        if (type == 3) {    // NTP: パケットに書いた時刻ちょうどに送り出す
                            dma_channel_wait_for_finish_blocking(dma_tx);
                            ntp_stamp(txframe, time_us_64());
                            int words = tx_encode(txbuf, txframe, n);
                            // 送り出す瞬間に割り込みが入らないようにする
                            busy_wait_until(from_us_since_boot(net.tx_at_us - 20));
                            uint32_t save = save_and_disable_interrupts();
                            while (time_us_64() < net.tx_at_us) {}
                            dma_channel_transfer_from_buffer_now(dma_tx, txbuf, words);
                            restore_interrupts(save);
                            tx_bytes += 8 + n + 4;
                            tx_count++;
                        } else {
                            send_frame(n);
                        }
                        us = time_us_32() - t0;     // 検出から送信開始まで
                        if (us > us_max) us_max = us;
                        if (type == 1) arp++; else if (type == 2) icmp++;
                        gpio_put(PIN_LED_ACK, 1);
                        led_off = make_timeout_time_ms(30);
                    }
                } else {
                    bad++;
                }
            } else if (r == RX_DROP) {
                drop++;                             // 自分宛てでない / 開始記号なし
            }
        }

        // Web からの要求でカウンタを 0 に戻す。カウンタを増やしたらここにも加える
        if (net.reset_req) {
            net.reset_req = 0;
            net_reset_counters();
            trig = good = bad = arp = icmp = drop = us_max = gaps = 0;
            rx_frames = seen_bad = 0;               // 差を取るための前回値も合わせる
            rxr.lost = rxr.miss = rxr.lag_max = 0;
            ui.rx_peak = ui.tx_peak = 0;
            memset(ntp_hist, 0, sizeof ntp_hist);
            count_from = time_us_64();
            log_add("counters reset");
        }

        // Web からの要求で再起動する。ウォッチドッグで発振回路以外をすべてリセットし、
        // ブート ROM から起動し直すので、RUN ボタンを押したときとほぼ同じ動きになる。
        if (net.reboot_at && time_us_64() >= net.reboot_at) {
            watchdog_reboot(0, 0, 0);
            while (true) tight_loop_contents();
        }

        // ======== 定期処理 ========
        uint64_t now_us = time_us_64();
        if (link == los) {                          // リンク状態の変化
            link = !los;
            log_add("link %s", link ? "up" : "down");
            if (link) net_link_up(now_us / 1000);
        }
        if (link && now_us >= next_poll) {          // DHCP / NTP のタイマー (1ms ごと)
            next_poll = now_us + 1000;
            int n = net_poll(now_us, txframe);
            if (n) send_frame(n);
        }
        if (now_us >= next_key) {                   // キー入力 (10ms ごと)。追加するならここ
            next_key = now_us + 10000;
            int c = getchar_timeout_us(0);
            if (c == 's' || c == 'S') ntp_request_now(now_us / 1000);
            if (c == 'g' || c == 'G') {
                ui_page ^= 1;
                shown_sec = 0;                      // すぐ描き直す
            }
        }

        // NTP / DHCP の返事が来た (new_sync は画面を描くまで残るので、ここでは使わない)
        if (net.sync_local != seen_sync || net.acks != seen_dhcp) {
            seen_sync = net.sync_local;
            seen_dhcp = net.acks;
            gpio_put(PIN_LED_ACK, 1);
            led_off = make_timeout_time_ms(50);
        }
        if (time_reached(led_off)) gpio_put(PIN_LED_ACK, 0);
        gps_task();
        pps_task(now_us);
        if (bad != seen_bad) {                          // FCS エラー: 短く点灯
            seen_bad = bad;
            err_off = make_timeout_time_ms(200);
        }
        // エラー LED: 点灯 = リンク断 / TX Fault, 点滅 = DHCP 未取得
        bool err = los || gpio_get(PIN_TXFLT) || !time_reached(err_off) ||
                   (net.dh < DH_BOUND && (now_us / 250000 & 1));
        gpio_put(PIN_LED_ERR, err);
        if (time_reached(next)) {                   // 統計 (1 秒ごと)
            next = make_timeout_time_ms(1000);
            uint32_t now = time_us_32(), span = now - last;
            last = now;
            ui.rx_kbps = (uint64_t)rx_bytes * 8000 / span;
            ui.tx_kbps = (uint64_t)tx_bytes * 8000 / span;
            rx_bytes = tx_bytes = 0;
            ui.rx_pps = (uint64_t)(good - rx_frames) * 1000000 / span;
            ui.tx_pps = (uint64_t)(tx_count - tx_prev) * 1000000 / span;
            rx_frames = good; tx_prev = tx_count;
            if (ui.rx_kbps > ui.rx_peak) ui.rx_peak = ui.rx_kbps;
            if (ui.tx_kbps > ui.tx_peak) ui.tx_peak = ui.tx_kbps;
            history_push(ui.rx_hist, ui.rx_kbps);
            history_push(ui.tx_hist, ui.tx_kbps);
            ui.proc_max = us_max;
            ui.link = !los; ui.crc_dma = crc_hw;
            ui.uptime_s = time_us_64() / 1000000;
            ui.frames = trig; ui.ok = good; ui.ng = bad; ui.drop = drop;
            ui.lost = rxr.lost; ui.miss = rxr.miss; ui.lag_max = rxr.lag_max;
            ui.rx_buf_us = rx_words_us(RING_WORDS);
            ui.count_s = (time_us_64() - count_from) / 1000000;
            // 直近 60 秒の NTP 要求数
            ui.ntp_min = net.ntp_served - ntp_hist[ntp_pos];
            ntp_hist[ntp_pos] = net.ntp_served;
            ntp_pos = (ntp_pos + 1) % 60;
            ui.arp = arp; ui.icmp = icmp; ui.gaps = gaps; ui.proc_us = us;
            sfp_get(&ui.sfp);
            us_max = 0;
        }

        // ======== 画面 ======== 表示中の時計の秒が変わったら描き直す
        // 時刻の計算は重いので 10ms ごとに行う
        uint64_t sec = shown_sec;
        if (now_us >= next_clock) {
            int64_t clk;
            next_clock = now_us + 10000;
            sec = clock_get(now_us, &clk) ? clk / 1000000 : now_us / 1000000;
        }
        if (!stdio_usb_connected()) {
            connected = false;
            ui_row = -1;
        } else if (!connected) {
            connected = true;
            // 端末が開かれた: 画面を消し、カーソルを隠す
            stdio_put_string("\x1b[2J\x1b[?25l", 10, false, false);
        } else if ((sec != shown_sec || net.new_sync) && ui_row < 0) {
            shown_sec = sec;
            net.new_sync = 0;
            ui_row = 0;
        }
        screen_task();
    }
}
