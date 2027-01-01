// GPS の時計、水晶のずれの計算、受信データの解析の PC 上テスト (gps.h)
//  ずれと雑音のある 1PPS を模擬し、計算結果と真の時刻を比べる。
//  問題があれば assert で止まり、すべて通れば "gps ok" と表示する。
// 実行: gcc -I.. test_gps.c -lm -o test_gps && ./test_gps
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "gps.h"

#define START_US 123456ull          // カウンタの開始時刻
#define UNIX0 1798700000ll

static double noise(double s) {     // 正規分布の雑音
    double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = rand() / (double)RAND_MAX;
    return s * sqrt(-2 * log(u)) * cos(6.283185307 * v);
}

// 真の時刻 t [s] に対応する Pico の時計 [ns]
static double ppm;
static double local_ns(double t) { return 3e9 + t * 1e9 * (1 + ppm * 1e-6); }

// 秒 k の 1PPS。PIO のカウンタ値に直してから、実際の変換を通す
static void edge(int k, double err_ns) {
    double t = local_ns(k) + err_ns;
    uint64_t c = (uint64_t)((t - START_US * 1000.0 + 9) * 3 / 16);
    gps_pps(pps_count_to_ns(~(uint32_t)c, START_US, (uint64_t)(t / 1000) + 300));
}

static void rmc_at(int k, int say, char status) {   // 秒 k の 100ms 後に、秒 say の RMC が届く
    int64_t s = UNIX0 + say;
    int sod = s % 86400;
    // UNIX0 は 2026-12-31。このテストは日付をまたがない範囲で使う
    char l[96];
    int n = sprintf(l, "$GPRMC,%02d%02d%02d.00,%c,,,,,,,311226,,", sod / 3600, sod / 60 % 60, sod % 60, status);
    uint8_t sum = 0;
    for (char *p = l + 1; *p; p++) sum ^= *p;
    sprintf(l + n, "*%02X", sum);
    assert(gps_sentence(l, (uint64_t)(local_ns(k + 0.1) / 1000)));
}

static void rmc(int k, char status) { rmc_at(k, k, status); }
static void rmc_as(int k, int say) { rmc_at(k, say, 'A'); }

static double clock_err_us(double t) {  // 時計の誤差 [us]
    return (double)(gps_unix_us((uint64_t)(local_ns(t) / 1000)) - UNIX0 * 1000000) - t * 1e6;
}

static void say(const char *p, uint64_t t) {     // $ とチェックサムを付けて 1 文を受信させる
    char l[120];
    uint8_t sum = 0;
    for (const char *q = p; *q; q++) sum ^= *q;
    sprintf(l, "$%s*%02X\r\n", p, sum);
    uint32_t before = gps.sentences;
    for (const char *q = l; *q; q++) gps_rx(*q, t);
    assert(gps.sentences == before + 1);
}
static void put(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> i * 8; }
static void ubx_say(int class, int id, const uint8_t *p, int len, uint64_t t) {
    uint8_t h[] = { class, id, len, len >> 8 }, a = 0, b = 0;
    gps_rx(0xB5, t); gps_rx(0x62, t);
    for (int i = 0; i < 4 + len; i++) {
        uint8_t c = i < 4 ? h[i] : p[i - 4];
        gps_rx(c, t); a += c; b += a;
    }
    gps_rx(a, t); gps_rx(b, t);
    assert(!gps.junk);
}

int main(void) {
    assert(gps_days(2026, 12, 31) * 86400 <= UNIX0 && UNIX0 + 8000 < (gps_days(2026, 12, 31) + 1) * 86400);
    static const double list[] = { -30, 0, 0.62, 20, 45 };
    for (int c = 0; c < 5; c++) {
        ppm = list[c];
        gps = (gps_t){0};
        double worst = 0, werr = 0;
        int k = 1;
        for (; k <= 300; k++) {
            edge(k, noise(20)); rmc(k, 'A');
            if (k > 64) {
                worst = fmax(worst, fabs(gps.freq_ppt / 1e6 - ppm));
                werr = fmax(werr, fabs(clock_err_us(k + 0.9)));
            }
        }
        // 測位が無効な間の、大きくずれた 1PPS では何も変わらない
        int32_t f = gps.freq_ppt;
        for (; k < 330; k++) { edge(k, 40000.0 * (k - 300)); rmc(k, 'V'); }
        assert(gps.freq_ppt == f);
        double hold = clock_err_us(359);
        assert(gps_state((uint64_t)(local_ns(359) / 1000)) == 2);
        assert(gps_state((uint64_t)(local_ns(361) / 1000)) == 0);
        // 復帰後の単発の雑音と、1 秒ずれた対応は捨てる
        edge(330, noise(20)); rmc(330, 'A');
        f = gps.freq_ppt;
        edge(331, 50000); rmc(331, 'A');
        assert(gps.ref_unix == UNIX0 + 330 && gps.freq_ppt == f);
        edge(332, noise(20)); rmc(333, 'A');
        assert(gps.ref_unix == UNIX0 + 330);
        edge(334, noise(20)); rmc(334, 'A');
        assert(gps.ref_unix == UNIX0 + 334 && gps.rejects == 0);
        // 1PPS の位置が本当に変わったときは、3 回目で受け入れる
        for (k = 335; k < 338; k++) { edge(k, 300000); rmc(k, 'A'); }
        assert(gps.ref_unix == UNIX0 + 337 && gps.fit_n == 1);
        printf("%+6.2f ppm: worst fit error %.2f ppb, clock %.2f us, 59 s holdover %.2f us\n",
               ppm, worst * 1000, werr, hold);
        assert(worst < 0.005 && werr < 1.6 && fabs(hold) < 2);
    }
    // 設定の変更中 (hold) に RMC が 1 秒遅れて隣の 1PPS と組になっても、時刻はずれない
    gps = (gps_t){0};
    ppm = 4;
    int q = 1;
    for (; q <= 100; q++) { edge(q, 0); rmc(q, 'A'); }
    gps.hold = 1;
    for (; q <= 130; q++) { edge(q, 0); rmc_as(q, q - 1); }
    assert(fabs(clock_err_us(q)) < 20);
    gps.hold = 0;
    for (; q <= 140; q++) { edge(q, 0); rmc(q, 'A'); }
    assert(fabs(clock_err_us(q)) < 5);

    // 通信速度の判断: UBX だけでも正しいと分かり、無音なら変えず、でたらめなら変える
    gps = (gps_t){0};
    uint64_t t = 1000000;
    static const uint8_t ubx[] = { 0xB5, 0x62, 5, 1, 2, 0, 6, 1, 0x0F, 0x38 };  // ACK-ACK
    for (int i = 0; i < 1000; i++, t += 100000)
        for (int j = 0; j < 10; j++) gps_rx(ubx[j], t);
    assert(!gps.junk && !gps_baud_wrong(t, 3000000));
    assert(!gps_baud_wrong(t + 60000000, 3000000));
    for (int i = 0; i < 40; i++) gps_rx(rand(), t + 4000000);
    assert(gps_baud_wrong(t + 4000000, 3000000));
    for (const char *p = "$GPTXT,01,01,02,x*"; *p; p++) gps_rx(*p, t);      // 途中で切れた文
    assert(!gps.sentences);
    // UART の状態
    gps = (gps_t){0};
    assert(gps_uart_state(9000000) == 0);
    for (int i = 0; i < 40; i++) gps_rx(0x80 + i, 9000000);
    assert(gps_uart_state(9000000) == 1);
    say("GPTXT,01,01,02,x", 9100000);
    assert(gps_uart_state(9200000) == 2 && gps_uart_state(13000000) == 0);

    // 位置、DOP、使用衛星 (NMEA)
    gps = (gps_t){0};
    t = 5000000;
    say("GPGSV,1,1,03,01,40,083,46,02,17,308,41,09,07,344,", t);
    say("GPGGA,012345.00,3540.50000,N,13945.25000,W,1,06,4.8,123.456,M,-20.000,M,,", t);
    say("GPGSA,A,3,01,,,,,,,,,,,,6.6,4.8,4.5", t);
    assert(gps.lat == 356750000 && gps.lon == -1397541667);
    assert(gps.msl_mm == 123456 && gps.alt_mm == 103456 && gps.hdop10 == 48);
    assert(gps.mode == 3 && gps.pdop10 == 66 && gps_fresh(gps.pos_at, t) && !gps.acc_at);
    assert(gps.sat[0].used == t && !gps.sat[1].used);
    assert(!gps_fresh(gps.pos_at, t + GPS_INFO_AGE_US));
    say("GPGGA,012345.00,,,,,0,00,99.9,,,,,,", t);              // 測位できなくなった
    assert(!gps_fresh(gps.pos_at, t));
    say("GPGST,012345.00,9.9,,,,3.0,4.0,12.0", t);
    assert(gps.acc2_mm == 5000 && gps.acc3_mm == 13000);
    // 精度と TTFF (UBX)
    uint8_t m[84] = {0};
    put(m + 20, 6000); put(m + 24, 8000); ubx_say(1, 2, m, 28, t);
    assert(gps.acc2_mm == 6000 && gps.acc3_mm == 10000);
    put(m + 20, ~0u); ubx_say(1, 2, m, 28, t);                  // 測位前の無効な値
    assert(!gps.acc_at);
    put(m + 40, 3000); put(m + 44, 4000); ubx_say(1, 7, m, 84, t);
    assert(gps.acc2_mm == 3000 && gps.acc3_mm == 5000);
    put(m + 8, 28300); ubx_say(1, 3, m, 16, t);
    assert(gps.ttff_ms == 28300 && gps_fresh(gps.ttff_at, t));

    puts("gps ok");
    return 0;
}
