// USB シリアルのモニタ画面 (ANSI / VT100 端末用)
//
// 1 回の呼び出しで 1 行だけ作る。整形に時間をかけると受信を取りこぼすため。
// 送信は main.c の screen_task() が行う。画面は 80 桁 x 24 行に収めること。
//
// 表示を変えるには
//   メイン画面は ui_line()、GPS ページは ui_gps_line() の該当する行番号を直す。
//   値を増やすときは ui_t に追加し、main.c の「統計 (1 秒ごと)」で代入する。
//
// メイン画面の行番号
//   0 見出し  1 時刻  2 GPS  3 サーバの利用数  4 NTP クライアント
//   6-8 ネットワーク  10-13 RX / TX  14-15 カウンタ  16-19 SFP  20 ログ見出し
//   21- ログ (LOG_LINES 行)
#pragma once
#include <stdlib.h>
#include "net.h"
#include "sfp.h"

#define HIST_LEN 48                 // グラフの幅 (秒)
#define LOG_LINES 3                 // ログの行数。合計 24 行になるように決めている

// 画面と Web に出す値
typedef struct {
    int link, crc_dma;
    uint32_t uptime_s;
    uint32_t rx_kbps, tx_kbps, rx_pps, tx_pps, rx_peak, tx_peak;
    uint32_t rx_hist[HIST_LEN], tx_hist[HIST_LEN];      // 最後が最新
    uint32_t frames, ok, ng, drop, arp, icmp, proc_us, proc_max;
    uint32_t gaps;                      // 連番の抜けから数えた ping のロス
    uint32_t miss;                      // 開始記号が見つからなかった回数 (フレームを失った疑い)
    uint32_t lag_max;                   // 受信処理の遅れの最大 [us] (rx_buf_us を超えると上書きされる)
    uint32_t rx_buf_us;                 // 受信バッファの長さ [us]
    uint32_t count_s;                   // カウンタを数え始めてからの秒数
    uint32_t lost, ntp_min;             // 処理が遅れて受信バッファの一部が上書きされた回数, 直近 1 分の NTP 要求数
    sfp_t sfp;
} ui_t;

// ログ欄。ui_log_pos は次に書く (= 最も古い) 行
static char ui_log[LOG_LINES][72];
static int ui_log_pos;

// 文字の色
#define C_HEAD "\x1b[1;36m"
#define C_OK   "\x1b[1;32m"
#define C_WARN "\x1b[1;33m"
#define C_BAD  "\x1b[1;31m"
#define C_END  "\x1b[0m"

static int ui_dbm10(float mw) {             // mW を dBm (10 倍した値) に
    return mw > 0 ? (int)lrintf(100.0f * log10f(mw)) : -400;
}

// 衛星の系統の略称
static const char *ui_sys(char c) {
    return c == 'P' ? "GPS" : c == 'L' ? "GLO" : c == 'A' ? "GAL" : c == 'B' ? "BDS"
         : c == 'Q' ? "QZS" : "???";
}

// GPS の UART の状態と通信速度
static const char *ui_uart(char *d, size_t size, uint64_t now_us) {
    static const char *const fmt[] = { "no data (%d bps)", "searching (%d bps)", "%d bps" };
    snprintf(d, size, fmt[gps_uart_state(now_us)], gps.baud);
    return d;
}

// 水晶のずれを "+0.621 ppm" の形にする
static void ui_xtal(char *d, size_t size) {
    int p = gps_xtal_ppb();
    snprintf(d, size, "%s%d.%03d ppm", p < 0 ? "-" : "+", abs(p) / 1000, abs(p) % 1000);
}

// 履歴を文字の濃さで表す。最大値に合わせて自動で縮尺が変わる。
static void ui_graph(char *s, const uint32_t *h) {
    static const char level[] = " .:-=+*#";
    uint32_t max = 1;
    for (int i = 0; i < HIST_LEN; i++) if (h[i] > max) max = h[i];
    for (int i = 0; i < HIST_LEN; i++)
        s[i] = level[h[i] ? 1 + (uint64_t)h[i] * 6 / max : 0];
    s[HIST_LEN] = 0;
}

// メイン画面の n 行目を o に書き、長さを返す。最後の行の次では 0 を返す。
// 先頭行で左上に戻り、各行の終わりで残りを消すので、同じ場所が書き換わる。
static int ui_line(int n, char *o, size_t size, const ui_t *u, uint64_t now_us) {
    uint64_t now = now_us / 1000;
    const sfp_t *m = &u->sfp;
    char t[128] = "", g[HIST_LEN + 1];
    switch (n) {
    case 0:
        snprintf(t, sizeof t, C_HEAD "%s - 100BASE-FX monitor" C_END "  up %u:%02u:%02u"
                 "  %02x:%02x:%02x:%02x:%02x:%02x",
                 HOSTNAME, (unsigned)(u->uptime_s / 3600),
                 (unsigned)(u->uptime_s / 60 % 60), (unsigned)(u->uptime_s % 60),
                 my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5]);
        break;
    case 1: {
        int64_t u_us;
        int src = clock_get(now_us, &u_us);
        if (src) {
            char d[32];
            time_str(d, sizeof d, u_us);
            d[19] = 0;                                  // ミリ秒は表示しない
            snprintf(t, sizeof t, C_HEAD "TIME " C_END "  %s JST  (%s)", d,
                     src == 1 ? "GPS" : "NICT");
        } else snprintf(t, sizeof t, C_HEAD "TIME " C_END "  ----------- --:--:-- JST");
        break;
    }
    case 2: {
        int st = gps_state(now_us);
        const gps_sat_t *list[GPS_MAX_SATS];
        char x[24];
        ui_xtal(x, sizeof x);
        snprintf(t, sizeof t, C_HEAD "GPS  " C_END "  %s  sats %d/%d  xtal %s%s",
                 st == 1 ? C_OK "LOCKED  " C_END : st == 2 ? C_WARN "HOLDOVER" C_END
                         : C_BAD "NO LOCK " C_END,
                 gps.sats, gps_sat_list(list, now_us), x,
                 now_us - gps.last_nmea > 3000000 ? "  no NMEA" : "");
        break;
    }
    case 3:
        snprintf(t, sizeof t, "       NTP server: %u requests  last %s   web: %u",
                 (unsigned)net.ntp_served,
                 net.ntp_last_client ? ip_str(net.ntp_last_client) : "-",
                 (unsigned)net.web_served);
        break;
    case 4: {
        char d[32] = "";
        if (net.vs_gps_valid)
            snprintf(d, sizeof d, "  NICT-GPS %ld us", (long)net.vs_gps_us);
        snprintf(t, sizeof t, "       NICT %s  next %us  %d/%d/h%s",
                 net.tm != TM_IDLE ? "syncing" : net.synced ? "ok" : "--",
                 net.ntp_next > now ? (unsigned)((net.ntp_next - now) / 1000) : 0,
                 ntp_used(now), NTP_PER_HOUR, d);
        break;
    }
    case 6: {
        static const char *const st[] = { "DISCOVER", "REQUEST", "BOUND", "RENEW", "REBIND" };
        unsigned left = net.dh >= DH_BOUND && net.expire > now ? (net.expire - now) / 1000 : 0;
        snprintf(t, sizeof t, C_HEAD "NET  " C_END "  link %s   DHCP %s  lease %us",
                 u->link ? C_OK "UP  " C_END : C_BAD "DOWN" C_END, st[net.dh], left);
        break;
    }
    case 7:
        snprintf(t, sizeof t, "       IP  %-15s  mask %s", ip_str(net.ip), ip_str(net.mask));
        break;
    case 8:
        snprintf(t, sizeof t, "       GW  %-15s  DNS  %s", ip_str(net.gw), ip_str(net.dns));
        break;
    case 10: case 12: {
        int rx = n == 10;
        uint32_t k = rx ? u->rx_kbps : u->tx_kbps, p = rx ? u->rx_peak : u->tx_peak;
        snprintf(t, sizeof t, C_HEAD "%s   " C_END "  %3u.%03u Mbps %6u fps  peak %u.%03u",
                 rx ? "RX" : "TX", (unsigned)(k / 1000), (unsigned)(k % 1000),
                 (unsigned)(rx ? u->rx_pps : u->tx_pps),
                 (unsigned)(p / 1000), (unsigned)(p % 1000));
        break;
    }
    case 11: case 13:
        ui_graph(g, n == 11 ? u->rx_hist : u->tx_hist);
        snprintf(t, sizeof t, "       |%s|", g);
        break;
    case 14:
        snprintf(t, sizeof t, "       frames %u  ok %u  ng %u  drop %u  late %u  miss %u", (unsigned)u->frames,
                 (unsigned)u->ok, (unsigned)u->ng, (unsigned)u->drop, (unsigned)u->lost,
                 (unsigned)u->miss);
        break;
    case 15:
        snprintf(t, sizeof t, "       reply: arp %u  ping %u   proc %u us (max %u)  crc %s",
                 (unsigned)u->arp, (unsigned)u->icmp, (unsigned)u->proc_us,
                 (unsigned)u->proc_max, u->crc_dma ? "dma" : "sw");
        break;
    case 16:
        if (!m->present)
            snprintf(t, sizeof t, C_HEAD "SFP  " C_END "  " C_BAD "no I2C response" C_END);
        else
            snprintf(t, sizeof t, C_HEAD "SFP  " C_END "  %s  %s  rev %s%s", m->vendor, m->pn,
                     m->rev, m->cksum_ok ? "" : C_WARN "  (bad checksum)" C_END);
        break;
    case 17:
        if (m->present)
            snprintf(t, sizeof t, "       SN %s  date %s  %unm %uMBd", m->sn, m->date,
                     m->wavelength, m->rate_mbd);
        break;
    case 18: case 19:
        if (!m->present) break;
        if (!m->ddm) {
            if (n == 18) snprintf(t, sizeof t, "       no diagnostics (DDM) on this module");
        } else if (n == 18) {
            int c = (int)lrintf(m->temp * 10), v = (int)lrintf(m->vcc * 100);
            int b = (int)lrintf(m->bias_ma * 10);
            snprintf(t, sizeof t, "       temp %s%d.%d C   Vcc %d.%02d V   TX bias %d.%d mA",
                     c < 0 ? "-" : "", abs(c) / 10, abs(c) % 10, v / 100, v % 100,
                     b / 10, b % 10);
        } else {
            int tx = ui_dbm10(m->tx_mw), rx = ui_dbm10(m->rx_mw);
            snprintf(t, sizeof t, "       TX power %s%d.%d dBm   RX power %s%d.%d dBm",
                     tx < 0 ? "-" : "", abs(tx) / 10, abs(tx) % 10,
                     rx < 0 ? "-" : "", abs(rx) / 10, abs(rx) % 10);
        }
        break;
    case 20:
        snprintf(t, sizeof t, C_HEAD "LOG" C_END "                  [s] sync now  [g] GPS page");
        break;
    default:
        if (n >= 21 && n < 21 + LOG_LINES)
            snprintf(t, sizeof t, "  %s", ui_log[(ui_log_pos + n - 21) % LOG_LINES]);
        else if (n >= 21 + LOG_LINES)
            return 0;
    }
    return snprintf(o, size, "%s%s\x1b[K%s", n ? "" : "\x1b[H", t,
                    n == 20 + LOG_LINES ? "\x1b[J" : "\r\n");
}

// GPS ページの n 行目を作る (使い方は ui_line と同じ)。
// 衛星の並びが描画の途中で変わらないよう、一覧は先頭行で一度だけ作る。
static int ui_gps_line(int n, char *o, size_t size, uint64_t now_us) {
    static const gps_sat_t *list[GPS_MAX_SATS];
    static int count;
    char t[128] = "";
    int st = gps_state(now_us);
    if (n >= 24) return 0;
    if (n == 0) {
        count = gps_sat_list(list, now_us);
        snprintf(t, sizeof t, C_HEAD "%s - GPS" C_END, HOSTNAME);
    } else if (n == 1) {
        int64_t u;
        char d[32] = "-";
        if (clock_get(now_us, &u)) { time_str(d, sizeof d, u); d[19] = 0; }
        snprintf(t, sizeof t, C_HEAD "TIME " C_END "  %s JST", d);
    } else if (n == 2) {
        char b[32];
        snprintf(t, sizeof t, C_HEAD "STATE" C_END "  %s  PPS %u  NMEA %u  UART %s",
                 st == 1 ? "LOCKED" : st == 2 ? "HOLDOVER" : "NO LOCK",
                 (unsigned)gps.pps_count, (unsigned)gps.sentences, ui_uart(b, sizeof b, now_us));
    } else if (n == 3) {
        char x[24];
        ui_xtal(x, sizeof x);
        snprintf(t, sizeof t, C_HEAD "XTAL " C_END "  %s  PPS %u.%03u us  resid %ld ns  fit %d",
                 x, (unsigned)(gps.interval_ns / 1000), (unsigned)(gps.interval_ns % 1000),
                 (long)gps.resid_ns, gps.fit_n);
    } else if (n == 4) {
        snprintf(t, sizeof t, C_HEAD "FIX  " C_END "  quality %d  used %d  in view %d  HDOP %d.%d",
                 gps.quality, gps.sats, count, gps.hdop10 / 10, gps.hdop10 % 10);
    } else if (n == 5) {
        if (gt.st == GT_OPEN)
            snprintf(t, sizeof t, C_HEAD "TCP  " C_END "  port %d  %s  sent %u  dropped %u  %s %u",
                     GPS_TCP_PORT, ip_str(gt.ip), (unsigned)gt.sent, (unsigned)gt.dropped,
                     gt.allow ? "WRITE" : "read only", (unsigned)gt.written);
        else
            snprintf(t, sizeof t, C_HEAD "TCP  " C_END "  port %d  %s", GPS_TCP_PORT,
                     GPS_TCP_PORT ? "waiting" : "disabled");
    } else if (n == 6) {
        snprintf(t, sizeof t, "SYS PRN EL  AZ SNR             SYS PRN EL  AZ SNR");
    } else if (n >= 7 && n < 22) {
        int len = 0;
        for (int k = 0; k < 2; k++) {
            int i = (n - 7) * 2 + k;
            if (i >= count) break;
            const gps_sat_t *s = list[i];
            char bar[13];
            int w = s->snr / 4 > 12 ? 12 : s->snr / 4;
            memset(bar, '#', w); memset(bar + w, ' ', 12 - w); bar[12] = 0;
            len += snprintf(t + len, sizeof t - len, "%s %3u %2u %3u %3u %s  ",
                            ui_sys(s->sys), s->prn, s->el, s->az, s->snr, bar);
        }
    } else if (n == 23) {
        snprintf(t, sizeof t, "[g] main page  [s] NTP sync now");
    }
    return snprintf(o, size, "%s%s\x1b[K%s", n ? "" : "\x1b[H", t,
                    n == 23 ? "\x1b[J" : "\r\n");
}
