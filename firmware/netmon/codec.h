// 100BASE-FX の符号化と復号 (4B5B + NRZI)
//
// 線路上の形式
//   4 ビット -> 5 ビットの符号 (4B5B)。下位 4 ビットを先に、符号は上位ビットから送る。
//   NRZI: 1 = 信号を反転, 0 = そのまま。アイドルは 1 の連続なので毎ビット反転する。
//   フレーム = J K (開始) + プリアンブル残り + SFD + 本体 + FCS + T R (終端)
//
// 復号の考え方
//   1 ビットを 3 回サンプリングし、「前の変化からの間隔 / 3 の四捨五入」でビット数を
//   求める。変化のたびに数え直すので、送り側とのクロック差は積み重ならない。
//
// ハードウェアに依存しないので、PC 上でもテストできる (test/test_codec.c)。
#pragma once
#include <stdint.h>
#include <stddef.h>

// 開始記号と終端記号 (10 ビット, 左から順に線路へ出る)
#define JK_CODE     0x311       // 11000 10001
#define TR_CODE     0x1A7       // 01101 00111
#define RAW_MAX     1600        // 復号結果の最大バイト数

// 4 ビットの値 -> 5 ビットの符号
static const uint8_t code4b5b[16] = {
    0x1E, 0x09, 0x14, 0x15, 0x0A, 0x0B, 0x0E, 0x0F,
    0x12, 0x13, 0x16, 0x17, 0x1A, 0x1B, 0x1C, 0x1D };

// 復号用の表: nrzi_lut[状態][8 サンプル分の変化位置]
//   状態   = 前の変化からのサンプル数 (15 で頭打ち)
//   [31:16] 得られたビット列, [13:10] 次の状態, [7:0] ビット数
// decode.S がシフト量や表の位置としてそのまま使える並びにしてある。
static uint32_t nrzi_lut[16][256];
static int16_t  dec10[1024];    // 10 ビットの符号 -> 1 バイト (不正な符号は -1)
static uint16_t enc8[256];      // 1 バイト -> 10 ビットの符号
static uint32_t crc_tbl[256];   // CRC-32 の表

// すべての表を作る。起動時に 1 回だけ呼ぶ。
static void codec_init(void) {
    // 8 サンプル分の処理をすべての状態について先に計算しておく
    for (int st = 0; st < 16; st++)
        for (int e = 0; e < 256; e++) {
            uint32_t c = st, out = 0, n = 0;
            for (int i = 0; i < 8; i++) {
                if (c < 15) c++;
                if (e >> i & 1) {
                    uint32_t k = (c + 1) / 3;       // c / 3 の四捨五入
                    if (k < 1) k = 1;
                    out = (out << k) | 1;
                    n += k;
                    c = 0;
                }
            }
            nrzi_lut[st][e] = (out << 16) | (c << 10) | n;
        }
    for (int i = 0; i < 1024; i++) dec10[i] = -1;
    for (int lo = 0; lo < 16; lo++)
        for (int hi = 0; hi < 16; hi++) {
            uint32_t sym = (code4b5b[lo] << 5) | code4b5b[hi];
            dec10[sym] = lo | (hi << 4);
            enc8[lo | (hi << 4)] = sym;
        }
    for (int i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int j = 0; j < 8; j++) c = (c >> 1) ^ (0xedb88320 & -(c & 1));
        crc_tbl[i] = c;
    }
}

// Ethernet の FCS (CRC-32) をソフトウェアで計算する
static uint32_t eth_crc32_sw(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffff;
    while (n--) c = (c >> 8) ^ crc_tbl[(c ^ *p++) & 0xff];
    return ~c;
}

// 実際に使う CRC 関数。Pico では main.c が DMA 版に差し替える。
static uint32_t (*eth_crc32)(const uint8_t *, size_t) = eth_crc32_sw;

// rx_feed() の状態。acc に復号したビットをため、10 ビットごとに 1 バイトにする。
// sync は J/K を見つけて区切り位置が決まったかどうか。
typedef struct {
    uint32_t acc;
    int nbits, len, sync;
    uint8_t state, prev;
    uint8_t raw[RAW_MAX];
} rx_dec_t;

// 受信を最初からやり直す
static inline void rx_reset(rx_dec_t *d) {
    d->acc = 0; d->nbits = 0; d->len = 0; d->sync = 0;
    d->state = 15; d->prev = 0;
}

// 8 サンプル (bit0 が最も古い) を処理する。フレームの終わりで 1 を返す。
// 動作が分かりやすい C 版。本体の復号には同じ処理の高速版 decode.S を使う。
static inline int rx_feed(rx_dec_t *d, uint8_t s) {
    // 1 つ前のサンプルとの XOR で、変化した位置が 1 になる
    uint8_t edges = s ^ (uint8_t)((s << 1) | d->prev);
    d->prev = s >> 7;
    uint32_t v = nrzi_lut[d->state][edges];
    int k = v & 0xff;
    d->state = (v >> 10) & 15;
    d->acc = (d->acc << k) | (v >> 16);
    if (!d->sync) {
        // 新しく入ったビットの各位置で J/K と一致するか調べる
        for (int i = k - 1; i >= 0; i--)
            if (((d->acc >> i) & 0x3ff) == JK_CODE) {
                d->sync = 1;
                d->nbits = i;
                break;
            }
        if (!d->sync) return 0;
    } else {
        d->nbits += k;
    }
    // 10 ビットたまるごとに 1 バイト。表にない符号 (T/R など) が来たら終わり
    while (d->nbits >= 10) {
        d->nbits -= 10;
        int b = dec10[(d->acc >> d->nbits) & 0x3ff];
        if (b < 0 || d->len >= RAW_MAX) return 1;
        d->raw[d->len++] = b;
    }
    return 0;
}

// 復号結果から SFD (0xD5) を探し、FCS を確認する。
// 正しければ *frame に宛先 MAC の位置を入れ、FCS を除いた長さを返す。不正なら 0。
static int rx_frame(const rx_dec_t *d, const uint8_t **frame) {
    for (int i = 0; i < 8 && i < d->len; i++) {
        if (d->raw[i] != 0xD5) continue;
        const uint8_t *f = d->raw + i + 1;
        int n = d->len - i - 1;
        if (n < 64) return 0;
        uint32_t fcs = f[n-4] | f[n-3] << 8 | f[n-2] << 16 | (uint32_t)f[n-1] << 24;
        if (eth_crc32(f, n - 4) != fcs) return 0;
        *frame = f;
        return n - 4;
    }
    return 0;
}

// ビット列を 32 ビット単位に詰めるための作業領域
typedef struct { uint32_t *buf; int words, free; uint32_t cur; } bitw_t;

static inline void put_bits(bitw_t *w, uint32_t v, int n) {     // 上位から詰める (n < 32)
    if (n < w->free) {
        w->free -= n;
        w->cur |= v << w->free;
    } else {
        int rest = n - w->free;
        w->buf[w->words++] = w->cur | (v >> rest);
        w->free = 32 - rest;
        w->cur = rest ? v << w->free : 0;
    }
}

// フレーム f (FCS なし, 60 バイト以上) を符号化して buf に入れ、ワード数を返す。
// NRZI への変換は送信側の PIO が行うので、ここでは 4B5B までの処理でよい。
static int tx_encode(uint32_t *buf, const uint8_t *f, int n) {
    bitw_t w = { buf, 0, 32, 0 };
    uint32_t fcs = eth_crc32(f, n);
    put_bits(&w, JK_CODE, 10);                  // プリアンブルの 1 バイト目の代わり
    for (int i = 0; i < 6; i++) put_bits(&w, enc8[0x55], 10);
    put_bits(&w, enc8[0xD5], 10);
    int i = 0;
    for (; i + 1 < n; i += 2) put_bits(&w, (uint32_t)enc8[f[i]] << 10 | enc8[f[i+1]], 20);
    if (i < n) put_bits(&w, enc8[f[i]], 10);
    for (i = 0; i < 4; i++) put_bits(&w, enc8[(fcs >> (8 * i)) & 0xff], 10);
    put_bits(&w, TR_CODE, 10);
    w.buf[w.words++] = w.cur | (0xffffffffu >> (32 - w.free));  // 残りはアイドル (1) で埋める
    return w.words;
}
