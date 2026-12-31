// fx_capture : 100BASE-FX の受信波形を取り込み、USB シリアルで PC へ送る
//
// PC 側は fxrecv.py で受け取る。受信の仕組みは netmon と同じだが、こちらは復号せず
// 生のサンプルを送るので、信号の確認や復号方法の検討に使える。
//   フレーム開始を検出すると、その前後を cap[] にコピーして送る。
//   SW0 を押すと、検出を待たずにその場で取り込む (アイドルや配線の確認用)。
//
// 送信データの形式 (数値はすべてリトルエンディアン 32 ビット)
//   "FXC1", サンプル周波数 [Hz], フラグ (1 = SW0), ワード数, サンプル, CRC-32
//   サンプルは各ワードの bit0 が最も古い。
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/structs/bus_ctrl.h"
#include "fx_capture.pio.h"

// 1 ビット = 8ns を 3 回サンプリングするため 375MHz
#define SYS_KHZ     375000
#define PIN_RXD     10
#define PIN_TXD     11
#define PIN_RXLOS   15
#define PIN_SW0     20
#define PIN_LED_CAP 22
#define PIN_LED_LOS 26

#define RING_BITS   15                      // 32KB = 約 699us 分 (DMA リングの最大)
#define RING_WORDS  ((1u << RING_BITS) / 4)
#define RING_MASK   (RING_WORDS - 1)
#define PRE_WORDS   32                      // 検出前の約 2.7us も含める
#define CAP_WORDS   1600                    // 約 136us 分 (最大長フレームが入る)

static uint32_t ring[RING_WORDS] __attribute__((aligned(1u << RING_BITS)));
static uint32_t cap[CAP_WORDS];
// DMA の転送回数。終わるたびに dma_ctrl が書き戻して再開する
static uint32_t dma_reload = 0x10000;
static int dma_data, dma_ctrl;

// 受信サンプリングを開始する。以後は CPU なしで ring[] に書き続ける。
static void capture_start(PIO pio, uint sm) {
    uint off = pio_add_program(pio, &fx_sample_program);
    pio_sm_config c = fx_sample_program_get_default_config(off);
    sm_config_set_in_pins(&c, PIN_RXD);
    sm_config_set_in_shift(&c, true, true, 32);     // 最初のサンプルが bit0
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(pio, sm, off, &c);

    dma_data = dma_claim_unused_channel(true);
    dma_ctrl = dma_claim_unused_channel(true);

    dma_channel_config d = dma_channel_get_default_config(dma_data);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_ring(&d, true, RING_BITS);
    channel_config_set_dreq(&d, pio_get_dreq(pio, sm, false));
    channel_config_set_chain_to(&d, dma_ctrl);
    channel_config_set_high_priority(&d, true);

    // データ用チャネルが終わるたびに再開させる
    dma_channel_config k = dma_channel_get_default_config(dma_ctrl);
    channel_config_set_transfer_data_size(&k, DMA_SIZE_32);
    channel_config_set_read_increment(&k, false);
    channel_config_set_write_increment(&k, false);
    dma_channel_configure(dma_ctrl, &k,
        &dma_hw->ch[dma_data].al1_transfer_count_trig, &dma_reload, 1, false);

    dma_channel_configure(dma_data, &d, ring, &pio->rxf[sm], dma_reload, true);
    pio_sm_set_enabled(pio, sm, true);
}

// アイドル信号を送り続ける (相手がリンクアップできるように)
static void idle_tx_start(PIO pio, uint sm) {
    uint off = pio_add_program(pio, &fx_idle_program);
    pio_sm_config c = fx_idle_program_get_default_config(off);
    sm_config_set_set_pins(&c, PIN_TXD, 1);
    pio_gpio_init(pio, PIN_TXD);
    gpio_set_drive_strength(PIN_TXD, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_TXD, GPIO_SLEW_RATE_FAST);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_TXD, 1, true);
    pio_sm_init(pio, sm, off, &c);
    pio_sm_set_enabled(pio, sm, true);
}

// フレーム開始の検出を始める
static void ssd_start(PIO pio, uint sm) {
    uint off = pio_add_program(pio, &fx_ssd_program);
    pio_sm_config c = fx_ssd_program_get_default_config(off);
    sm_config_set_jmp_pin(&c, PIN_RXD);
    pio_sm_init(pio, sm, off, &c);
    pio_sm_set_enabled(pio, sm, true);
}

// DMA が次に書き込む位置 (ワード単位)
static inline uint32_t ring_pos(void) {
    return (dma_hw->ch[dma_data].write_addr - (uint32_t)ring) / 4;
}

// PC 側で転送の誤りを見つけるための CRC-32 (zlib.crc32 と同じ)
static uint32_t crc32_calc(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffff;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xedb88320 & -(c & 1));
    }
    return ~c;
}

// バイナリをそのまま送る (改行コードの変換をしない)
static void usb_write(const void *p, size_t n) {
    stdio_put_string((const char *)p, (int)n, false, false);
}

// cap[] を PC へ送る。形式はファイル先頭を参照
static void send_capture(uint32_t flags) {
    // 印の "FXC1" の後に、サンプル周波数, フラグ, ワード数
    uint32_t hdr[3] = { SYS_KHZ * 1000u, flags, CAP_WORDS };
    uint32_t crc = crc32_calc((const uint8_t *)cap, sizeof(cap));
    usb_write("FXC1", 4);
    usb_write(hdr, sizeof(hdr));
    usb_write(cap, sizeof(cap));
    usb_write(&crc, 4);
}

int main(void) {
    vreg_set_voltage(VREG_VOLTAGE_1_30);
    sleep_ms(10);
    set_sys_clock_khz(SYS_KHZ, true);

    stdio_usb_init();           // USB の 48MHz は clk_sys と別系統なので影響しない

    gpio_init(PIN_RXD);
    gpio_init(PIN_RXLOS);
    gpio_init(PIN_SW0);
    gpio_pull_up(PIN_SW0);
    gpio_init(PIN_LED_CAP);
    gpio_set_dir(PIN_LED_CAP, GPIO_OUT);
    gpio_init(PIN_LED_LOS);
    gpio_set_dir(PIN_LED_LOS, GPIO_OUT);

    // DMA を CPU より優先し、取りこぼしを防ぐ
    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS |
                            BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    PIO pio = pio0;
    idle_tx_start(pio, 0);      // 相手のリンクを維持する
    capture_start(pio, 1);
    ssd_start(pio, 2);
    sleep_ms(100);

    while (true) {
        uint32_t flags = 0, pos;
        while (!stdio_usb_connected())          // PC がポートを開くまで待つ
            sleep_ms(10);
        pio_interrupt_clear(pio, 0);            // 検出を開始
        while (true) {
            bool los = gpio_get(PIN_RXLOS);
            gpio_put(PIN_LED_LOS, los);
            if (!gpio_get(PIN_SW0)) { flags = 1; break; }
            if (pio_interrupt_get(pio, 0)) {
                if (!los) break;
                pio_interrupt_clear(pio, 0);
            }
        }
        // 検出位置の少し前から CAP_WORDS 分たまるのを待ってコピーする
        pos = ring_pos();
        uint32_t start = (pos - PRE_WORDS) & RING_MASK;
        while (((ring_pos() - start) & RING_MASK) < CAP_WORDS)
            tight_loop_contents();
        for (uint32_t i = 0; i < CAP_WORDS; i++)
            cap[i] = ring[(start + i) & RING_MASK];

        gpio_put(PIN_LED_CAP, 1);
        send_capture(flags);
        stdio_flush();
        gpio_put(PIN_LED_CAP, 0);
        while (!gpio_get(PIN_SW0)) sleep_ms(10);    // SW0 が離されるまで待つ
    }
}
