// SFP モジュール情報の解析 (SFF-8472)
//
// I2C で読んだ生データを sfp_t に直すだけの部分。読み出しは sfp_i2c.h が行う。
// 配列の添字は、規格書のバイト番号と同じ。
//   A0h (7 ビットアドレス 0x50): 型番、シリアルなどの固定情報
//   A2h (7 ビットアドレス 0x51): 温度や光パワーなどの現在値 (DDM 対応品のみ)
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

typedef struct {
    // 応答あり, 現在値あり, 外部校正, アドレス切替が必要, チェックサム正常
    int present, ddm, ext_cal, addr_change, cksum_ok;
    char vendor[17], pn[17], rev[5], sn[17], date[9];
    unsigned wavelength, rate_mbd;      // 波長 [nm], 公称速度 [MBd]
    float temp, vcc, bias_ma, tx_mw, rx_mw; // 温度 [C], 電圧 [V], 電流 [mA], 光 [mW]
} sfp_t;

// 固定長の文字列を取り出し、末尾の空白を除く
static void sfp_text(char *d, const uint8_t *s, int n) {
    for (int i = 0; i < n; i++) d[i] = s[i] >= 32 && s[i] < 127 ? s[i] : ' ';
    while (n && d[n-1] == ' ') n--;
    d[n] = 0;
}

// 固定情報を読み取る
static void sfp_parse_id(sfp_t *s, const uint8_t *a) {          // A0h の 96 バイト
    uint8_t sum = 0;
    for (int i = 0; i < 63; i++) sum += a[i];
    s->cksum_ok = sum == a[63];
    s->present = 1;
    sfp_text(s->vendor, a + 20, 16);
    sfp_text(s->pn, a + 40, 16);
    sfp_text(s->rev, a + 56, 4);
    sfp_text(s->sn, a + 68, 16);
    sfp_text(s->date, a + 84, 8);
    s->wavelength = a[60] << 8 | a[61];
    s->rate_mbd = a[12] * 100;
    s->ddm = (a[92] & 0x40) != 0;
    s->ext_cal = (a[92] & 0x10) != 0;
    s->addr_change = (a[92] & 0x04) != 0;
}

// 上位バイトが先の 16 ビット値
static uint16_t sfp_u16(const uint8_t *p) { return p[0] << 8 | p[1]; }

// 上位バイトが先の 32 ビット浮動小数点数
static float sfp_float(const uint8_t *p) {
    uint32_t v = (uint32_t)sfp_u16(p) << 16 | sfp_u16(p + 2);
    float f; memcpy(&f, &v, 4);
    return f;
}

// 外部校正のモジュール用: 値 = 傾き (8.8 固定小数点) x 生の値 + オフセット
static float sfp_cal(const uint8_t *a, int at, float raw) {
    return raw * sfp_u16(a + at) / 256.0f + (int16_t)sfp_u16(a + at + 2);
}

// 現在値を読み取る。最後に規格の単位から実際の単位へ直す。
static void sfp_parse_diag(sfp_t *s, const uint8_t *a) {        // A2h の 128 バイト
    float t = (int16_t)sfp_u16(a + 96), v = sfp_u16(a + 98), i = sfp_u16(a + 100);
    float tx = sfp_u16(a + 102), rx = sfp_u16(a + 104);
    if (s->ext_cal) {
        // 受信パワーだけは 4 次式で校正する
        float x = rx;
        rx = sfp_float(a + 56);
        for (int k = 1; k < 5; k++) rx = rx * x + sfp_float(a + 56 + 4 * k);
        i = sfp_cal(a, 76, i);
        tx = sfp_cal(a, 80, tx);
        t = sfp_cal(a, 84, t);
        v = sfp_cal(a, 88, v);
    }
    s->temp = t / 256.0f;
    s->vcc = v * 100e-6f;
    s->bias_ma = i * 0.002f;
    s->tx_mw = tx * 0.0001f;
    s->rx_mw = rx * 0.0001f;
}
