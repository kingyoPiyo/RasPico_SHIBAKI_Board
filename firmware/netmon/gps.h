// GPS: NMEA と UBX の解析と、1PPS に合わせた時計
//
// 時刻の決め方
//   1PPS の立ち上がり = 秒のちょうど変わり目。その秒が何時何分何秒かは、直後に届く
//   RMC 文で分かる。この 2 つを組にして (ref_ns, ref_unix) に記録する。
//   秒の間は Pico の時計で補い、水晶のずれ (freq_ppt) で補正する。
//
// 水晶のずれの求め方
//   直近 64 秒分の 1PPS の時刻に直線を当てはめ (最小二乗法)、その傾きをずれとする。
//   測位が有効なときの 1PPS だけを使い、予測から大きく外れたものは捨てる。
//
// 時刻は起動からの値で受け取る (1PPS は ns、その他は us)。ハードウェアには依存しない。
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define GPS_HOLDOVER_US 60000000ull     // 1PPS が途切れても、この時間は時刻を出し続ける
#define GPS_FIT_S       64              // ずれの計算に使う長さ [秒]
#define GPS_MAX_SATS    48              // 覚えておく衛星の数
#define GPS_INFO_AGE_US 5000000ull      // 位置や精度は、この時間更新がなければ無効とみなす
#define GPS_SAT_AGE_US  5000000ull      // この時間報告がない衛星は一覧から外す

typedef struct {
    char sys;                           // P=GPS L=GLONASS A=Galileo B=BeiDou Q=QZSS
    uint8_t prn, el, snr;               // 番号, 仰角 [度], 信号強度 [dB-Hz]
    uint16_t az;                        // 方位角 [度]
    uint64_t seen;                      // 最後に報告された時刻
    uint64_t used;                      // 最後に測位に使われた時刻
} gps_sat_t;

typedef struct {
    int64_t pps_ns;                     // 最後の 1PPS の時刻 [ns]
    int64_t ref_unix;                   // ref_ns の 1PPS が示す UNIX 時刻 [秒]
    int64_t ref_ns;                     // 時計の基準にしている 1PPS の時刻 (0 = なし)
    uint64_t last_nmea;
    // 受信の状態 (gps_rx)
    uint64_t last_ok;                   // 正しい NMEA 文か UBX メッセージを最後に受けた時刻
    uint64_t last_byte;                 // 最後に何か 1 バイト届いた時刻
    int baud;                           // 今の UART の通信速度 [bps] (main.c が設定)
    uint32_t junk;                      // その後に届いたバイト数
    int hold;                           // 1 = 時計の合わせ直しを止める (設定の変更中)
    // 水晶のずれ
    int32_t freq_ppt;                   // ずれ [1e-12]。プラスは Pico の時計が進んでいる
    int freq_ok;                        // freq_ppt が使える
    int32_t resid_ns;                   // 最後の 1PPS と予測との差 [ns]
    int rejects;                        // 続けて捨てた回数
    uint32_t reject_total;              // 捨てた回数の合計
    int fit_n, fit_pos;                 // fit_xx の使用数と次に書く位置
    int64_t fit_sec[GPS_FIT_S], fit_ns[GPS_FIT_S];
    int sats, fix;                      // 測位に使った衛星数, 測位中か
    uint32_t pps_count, sentences;
    uint32_t interval_ns;               // 直近の 1PPS の間隔 (平滑化なし) [ns]
    int quality, hdop10;                // GGA 文の測位品質と HDOP (10 倍した値)
    // 測位結果。xxx_at は更新した時刻で、gps_fresh() で有効か調べる
    uint64_t pos_at, dop_at, acc_at, ttff_at;
    int32_t lat, lon;                   // 緯度, 経度 [1e-7 度]
    int32_t alt_mm, msl_mm;             // 高度 [mm]: 楕円体から, 平均海面から
    int mode;                           // 1 = 測位なし, 2 = 2D, 3 = 3D
    int pdop10;                         // PDOP (10 倍した値)
    uint32_t acc2_mm, acc3_mm;          // 精度の推定値 [mm]: 水平, 3 次元
    uint32_t ttff_ms;                   // 起動から測位できるまでの時間
    gps_sat_t sat[GPS_MAX_SATS];
} gps_t;

static gps_t gps;

// PIO カウンタの値 x を、起動からの時刻 [ns] に直す (PIO 側は netmon.pio の pps_count)。
// x は全ビット 1 から 2 クロックごとに 1 減る 32 ビット値で、約 23 秒で一周する。
// 今の時刻 now_us から現在のカウンタ値を計算し、そこから何カウント前かで一意に決める。
static int64_t pps_count_to_ns(uint32_t x, uint64_t start_us, uint64_t now_us) {
    uint64_t now = (now_us - start_us) * 375 / 2;       // 開始からのカウント数 (375MHz / 2)
    uint64_t at = now - (int64_t)(int32_t)((uint32_t)now - ~x);
    // 1 カウント = 16/3 ns。最後の 9ns は入力の同期回路と命令の遅れ (平均 3.5 クロック)
    return (int64_t)(start_us * 1000 + at * 16 / 3) - 9;
}

// 1PPS が来たら呼ぶ。t は立ち上がりの時刻 [ns]。
// ここでは記録だけ行い、測位が有効と分かってから gps_edge() で使う。
static void gps_pps(int64_t t) {
    int64_t d = t - gps.pps_ns;
    gps.interval_ns = d > 0 && d < 4000000000ll ? d : 0;
    gps.pps_ns = t;
    gps.pps_count++;
}

// 直近 GPS_FIT_S 秒の点に直線を当てはめ、傾き (= 水晶のずれ) を求める。
// 横軸 k = 秒, 縦軸 r = 理想の 1 秒刻みからの遅れ [ns]。整数だけで計算する。
static void gps_fit(int64_t sec, int64_t ns) {
    int64_t n = 0, sk = 0, sr = 0, skk = 0, skr = 0;
    for (int i = 0; i < gps.fit_n; i++) {
        int64_t k = sec - gps.fit_sec[i];               // 最新の点からさかのぼった秒数
        if (k < 0 || k >= GPS_FIT_S) continue;          // 途切れる前の古い点は使わない
        int64_t r = ns - gps.fit_ns[i] - k * 1000000000ll;
        n++; sk += k; sr += r; skk += k * k; skr += k * r;
    }
    // 途切れた後は、点が十分たまるまで前の値を使い続ける
    if (n < (gps.freq_ok ? 16 : 2)) return;
    gps.freq_ppt = (n * skr - sk * sr) * 1000 / (n * skk - sk * sk);
    gps.freq_ok = 1;
}

// Pico の時計で d [ns] 経ったとき、実際に経った時間 [ns] を返す
static int64_t gps_real_ns(int64_t d) {
    int64_t q = gps.freq_ppt - (int64_t)gps.freq_ppt * gps.freq_ppt / 1000000000000ll;
    // 桁あふれしないよう、秒と端数に分けて補正量を計算する
    return d - (d / 1000000000 * q / 1000 + d % 1000000000 * q / 1000000000000ll);
}

// 測位が有効な 1PPS (時刻 ns, UNIX 時刻 sec) を時計に反映する
static void gps_edge(int64_t sec, int64_t ns) {
    // 設定の変更中は RMC が 1 秒以上遅れて、隣の秒の 1PPS と組になることがある。
    // 誤った時刻に合わせないよう、今の時計と合うものだけを使う。
    if (gps.hold && !gps.ref_ns) return;
    if (gps.ref_ns) {
        int64_t dt = sec - gps.ref_unix;
        if (dt == 0) return;                            // 同じ秒の RMC が 2 回来た
        int64_t e = dt * 1000000000ll - gps_real_ns(ns - gps.ref_ns);
        // 許容範囲: ずれが分かっていれば 2us + 0.5us/秒、まだなら 200us/秒
        int64_t limit = gps.freq_ok ? 2000 + dt * 500 : dt * 200000;
        if (dt < 0 || e > limit || e < -limit) {
            // 雑音や、秒の対応の誤りとみなして捨てる。3 回続いたら最初から測り直す
            gps.reject_total++;
            if (gps.hold || ++gps.rejects < 3) return;
            gps.fit_n = gps.fit_pos = 0;
            gps.freq_ok = 0;
            e = 0;
        }
        gps.resid_ns = -e;                              // プラスは予測より遅く来た
    }
    gps.rejects = 0;
    gps.ref_unix = sec;
    gps.ref_ns = ns;
    gps.fit_sec[gps.fit_pos] = sec;
    gps.fit_ns[gps.fit_pos] = ns;
    gps.fit_pos = (gps.fit_pos + 1) % GPS_FIT_S;
    if (gps.fit_n < GPS_FIT_S) gps.fit_n++;
    gps_fit(sec, ns);
}

// 水晶のずれ [0.001ppm]。プラスは Pico の時計が進んでいることを示す。
static int gps_xtal_ppb(void) {
    return (gps.freq_ppt + (gps.freq_ppt < 0 ? -500 : 500)) / 1000;
}

// 衛星 1 機分の情報を更新する。空きがなければ、最も古いものを置き換える。
static void gps_sat_update(char sys, int prn, int el, int az, int snr, uint64_t now) {
    gps_sat_t *slot = 0, *old = &gps.sat[0];
    for (int i = 0; i < GPS_MAX_SATS; i++) {
        gps_sat_t *s = &gps.sat[i];
        if (s->sys == sys && s->prn == prn) { slot = s; break; }
        if (s->seen < old->seen) old = s;
    }
    if (!slot) { slot = old; slot->snr = 0; slot->seen = slot->used = 0; }
    // 同じ衛星が複数の周波数で報告されるときは、強い方を残す
    if (slot->seen && now - slot->seen < 500000 && snr < slot->snr) snr = slot->snr;
    slot->sys = sys; slot->prn = prn; slot->el = el; slot->az = az; slot->snr = snr;
    slot->seen = now;
}

// 受信中の衛星を信号の強い順に out へ並べ、数を返す。
// out は GPS_MAX_SATS 個分の大きさが必要。
static int gps_sat_list(const gps_sat_t **out, uint64_t now) {
    int n = 0;
    for (int i = 0; i < GPS_MAX_SATS; i++) {
        const gps_sat_t *s = &gps.sat[i];
        if (!s->sys || now - s->seen > GPS_SAT_AGE_US) continue;
        int k = n++;
        while (k > 0 && out[k-1]->snr < s->snr) { out[k] = out[k-1]; k--; }
        out[k] = s;
    }
    return n;
}

// 1 = 同期中, 2 = 1PPS が途切れて内蔵の時計で継続中, 0 = 時刻なし
static int gps_state(uint64_t now) {
    int64_t age = (int64_t)now - gps.ref_ns / 1000; // わずかに負になることがあるので符号付きで計算
    if (!gps.ref_ns || age > (int64_t)GPS_HOLDOVER_US) return 0;
    return age < 2500000 ? 1 : 2;
}

// 起動からの時刻 local を UNIX 時刻 [us] に直す (水晶のずれを補正)
static int64_t gps_unix_us(uint64_t local) {
    int64_t d = gps_real_ns((int64_t)local * 1000 - gps.ref_ns);
    return gps.ref_unix * 1000000 + (d + (d < 0 ? -500 : 500)) / 1000;
}

static int64_t gps_days(int y, int m, int d) {          // 1970-01-01 からの日数
    y -= m <= 2;
    int era = y / 400, yoe = y - era * 400;
    int doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097ll + doe - 719468;
}

// 16 進数 1 文字を数値に。不正な文字は、照合が必ず失敗する値にする。
static int hexval(char c) {
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -100;
}

// 数字 2 文字を数値に
static int two(const char *s) { return (s[0] - '0') * 10 + s[1] - '0'; }

// 先頭の 6 文字がすべて数字なら 1 (時刻や日付の確認用)
static int digits6(const char *s) {
    for (int i = 0; i < 6; i++) if (s[i] < '0' || s[i] > '9') return 0;
    return 1;
}

// at に更新された値が今も有効なら 1
static int gps_fresh(uint64_t at, uint64_t now) { return at && now - at < GPS_INFO_AGE_US; }

// 小数の文字列を、小数点以下 digits 桁の整数にする ("12.34", 3 -> 12340)
static int64_t gps_fixed(const char *s, int digits) {
    int neg = *s == '-', dot = 0;
    int64_t v = 0;
    for (s += neg; *s && (!dot || digits); s++) {
        if (*s == '.' && !dot) { dot = 1; continue; }
        if (*s < '0' || *s > '9') break;
        v = v * 10 + *s - '0';
        digits -= dot;
    }
    while (digits-- > 0) v *= 10;
    return neg ? -v : v;
}

// 度と分をつなげた "ddmm.mmmm" を 1e-7 度の単位に直す。neg は南緯・西経
static int32_t gps_degrees(const char *s, int neg) {
    int64_t v = gps_fixed(s, 7), deg = v / 1000000000;
    v = deg * 10000000 + (v % 1000000000 + 30) / 60;
    return neg ? -v : v;
}

// NMEA の 1 行 (改行なし) を処理する。s は書き換えられる。正しい文なら 1 を返す。
// 他の文を使いたいときは、GGA / GSA / RMC と同じように f[] を見る処理を追加する。
// f[0] が "$GPRMC" のような文の名前、f[1] 以降がカンマ区切りの各項目。
static int gps_sentence(char *s, uint64_t now) {
    if (s[0] != '$') return 0;
    // チェックサムの確認 ($ と * の間の XOR)
    uint8_t sum = 0;
    char *p = s + 1;
    while (*p && *p != '*') sum ^= *p++;
    if (*p != '*' || !p[1] || !p[2] || hexval(p[1]) * 16 + hexval(p[2]) != sum) return 0;
    *p = 0;
    gps.last_ok = now;
    gps.junk = 0;
    // カンマで分割する
    char *f[24];
    int n = 0;
    for (p = s; p && n < 24; ) {
        f[n++] = p;
        p = strchr(p, ',');
        if (p) *p++ = 0;
    }
    if (strlen(f[0]) != 6) return 0;
    gps.sentences++;
    gps.last_nmea = now;
    if (!strcmp(f[0] + 3, "GGA") && n > 8) {
        gps.quality = atoi(f[6]);
        gps.sats = atoi(f[7]);
        char *dot = strchr(f[8], '.');
        gps.hdop10 = atoi(f[8]) * 10 + (dot && dot[1] ? dot[1] - '0' : 0);
        if (n > 11 && gps.quality && *f[2] && *f[4]) {
            gps.lat = gps_degrees(f[2], *f[3] == 'S');
            gps.lon = gps_degrees(f[4], *f[5] == 'W');
            gps.msl_mm = gps_fixed(f[9], 3);
            gps.alt_mm = gps.msl_mm + gps_fixed(f[11], 3);      // ジオイド高を足す
            gps.pos_at = now;
        } else {
            gps.pos_at = 0;
        }
    }
    if (!strcmp(f[0] + 3, "GSA") && n > 17) {
        gps.mode = atoi(f[2]);
        gps.pdop10 = gps_fixed(f[15], 1);
        gps.dop_at = now;
        // f[3] - f[14] は測位に使った衛星。系統は f[18] (新しい形式) か番号から決める
        int id = n > 18 ? atoi(f[18]) : 0;
        for (int i = 3; i < 15; i++) {
            int prn = atoi(f[i]);
            char sys = id >= 1 && id <= 5 ? "PLABQ"[id - 1] : prn > 64 && prn < 97 ? 'L' : 'P';
            for (int k = 0; prn && k < GPS_MAX_SATS; k++)
                if (gps.sat[k].sys == sys && gps.sat[k].prn == prn) gps.sat[k].used = now;
        }
    }
    if (!strcmp(f[0] + 3, "GST") && n > 8 && *f[6] && *f[7] && *f[8]) {
        float a = gps_fixed(f[6], 3), b = gps_fixed(f[7], 3), c = gps_fixed(f[8], 3);
        gps.acc2_mm = sqrtf(a * a + b * b);
        gps.acc3_mm = sqrtf(a * a + b * b + c * c);
        gps.acc_at = now;
    }
    if (!strcmp(f[0] + 3, "GSV")) {
        char sys = f[0][2];                     // 衛星の系統: GP GL GA GB/BD GQ
        if (f[0][1] == 'B') sys = 'B';
        for (int i = 4; i + 3 < n; i += 4)
            if (*f[i])
                gps_sat_update(sys, atoi(f[i]), atoi(f[i+1]), atoi(f[i+2]), atoi(f[i+3]), now);
    }
    if (!strcmp(f[0] + 3, "RMC") && n > 9) {
        gps.fix = f[2][0] == 'A';
        // RMC は直前の 1PPS の時刻を表す。1PPS が最近来ているときだけ組にする
        if (gps.fix && gps.pps_ns && (int64_t)now - gps.pps_ns / 1000 < 950000 &&
            digits6(f[1]) && digits6(f[9]) && !f[9][6] &&
            (f[1][6] != '.' || atoi(f[1] + 7) == 0)) {
            gps_edge(gps_days(2000 + two(f[9] + 4), two(f[9] + 2), two(f[9])) * 86400 +
                     two(f[1]) * 3600 + two(f[1] + 2) * 60 + two(f[1] + 4), gps.pps_ns);
        }
    }
    return 1;
}

static uint32_t le32(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

// 正しく受信した UBX メッセージの中身を使う。NMEA の標準の文にはない精度と TTFF だけを読む。
// p は本体。len が大きいときは、先頭の UBX_KEEP バイトだけが入っている。
#define UBX_KEEP 64
static void gps_ubx_msg(int class, int id, const uint8_t *p, int len, uint64_t now) {
    if (class != 1) return;                             // NAV だけを使う
    const uint8_t *h = id == 2 && len >= 28 ? p + 20    // NAV-POSLLH
                     : id == 7 && len >= 84 ? p + 40    // NAV-PVT
                     : 0;
    if (h) {                                            // 水平と垂直の精度 [mm]
        float a = le32(h), b = le32(h + 4);
        // 測位できていないときは非常に大きい値になる。100km 以上は無効とみなす
        gps.acc_at = a < 1e8f && b < 1e8f ? now : 0;
        if (gps.acc_at) { gps.acc2_mm = a; gps.acc3_mm = sqrtf(a * a + b * b); }
    }
    if (id == 3 && len >= 16) {                         // NAV-STATUS
        gps.ttff_ms = le32(p + 8);
        gps.ttff_at = gps.ttff_ms ? now : 0;
    }
}

// u-blox 独自のバイナリ形式 (UBX) のメッセージを見分ける。
//   B5 62 class id 長さ(2) 本体 チェックサム(2)
// 出力が UBX だけに変更されても、通信速度が合っていると判断するためにも必要。
// 正しいメッセージの最後のバイトで 1 を返す。
static int gps_ubx(uint8_t c, uint64_t now) {
    static int pos, len, n;
    static uint8_t a, b, class, id, body[UBX_KEEP];
    if (pos == 0) { pos = c == 0xB5; return 0; }
    if (pos == 1) { pos = c == 0x62 ? 2 : c == 0xB5; a = b = 0; return 0; }
    if (pos < 6) {                                      // class, id, 長さ
        a += c; b += a;
        if (pos == 2) class = c;
        if (pos == 3) id = c;
        if (pos == 4) len = c;
        if (pos == 5 && (len |= c << 8) > 4096) { pos = 0; return 0; }
        n = 0;
        pos++;
        return 0;
    }
    if (pos == 6 && n < len) {
        if (n < UBX_KEEP) body[n] = c;
        n++; a += c; b += a;
        return 0;
    }
    if (pos == 6) { pos = c == a ? 7 : 0; return 0; }
    pos = 0;
    if (c != b) return 0;
    gps_ubx_msg(class, id, body, len, now);
    return 1;
}

// UART から 1 バイト受信するたびに呼ぶ
static void gps_rx(uint8_t c, uint64_t now) {
    static char line[96];
    static int len;
    gps.junk++;
    gps.last_byte = now;
    if (gps_ubx(c, now)) {
        gps.last_ok = now;
        gps.junk = 0;
    }
    if (c == '$') len = 0;
    if (c == '\r' || c == '\n') {
        line[len] = 0;
        if (len) gps_sentence(line, now);
        len = 0;
    } else if (len < (int)sizeof line - 1) {
        line[len++] = c;
    }
}

// UART の状態: 2 = 正しく受信中, 1 = 何か届くが読めない (通信速度を探している), 0 = 無音
static int gps_uart_state(uint64_t now) {
    if (gps.last_ok && now - gps.last_ok < 3000000) return 2;
    return gps.last_byte && now - gps.last_byte < 3000000;
}

// 通信速度が合っていないようなら 1。
// 何も届かないだけのときは 0 にする。出力をすべて止めた GPS にも、今の速度で
// 設定を送れるようにするため。
static int gps_baud_wrong(uint64_t now, uint64_t limit_us) {
    return gps.junk >= 32 && now - gps.last_ok > limit_us;
}
