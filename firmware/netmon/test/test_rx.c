// 受信処理の PC 上テスト (rxring.h, rx.h, codec.h)
//  仮想の時計で波形を流し、DMA と CPU の処理時間を模擬する。
//  ・間隔の短い連続フレーム  ・他の機器宛ての長いフレームの直後
//  ・重い処理が重なったとき  ・処理に時間のかかる最大長フレームの直後  ・メインループが遅れたとき、を含めて、取りこぼしと受信時刻の誤差を調べる。
// 実行: gcc -O2 -I.. test_rx.c -o test_rx && ./test_rx
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define RING_WORDS 16384
static const uint8_t my_mac[6] = { 2, 0, 0, 0x37, 0, 0xD2 };

// ---- 波形: 1 ビット 8ns のレベルを並べたもの ----
#define MAXBITS 80000000
static uint8_t *lev;
static int nlev;
static double vt;                       // 仮想の時刻 [us]
static double ph;                       // サンプリングの位相 [サンプル]
static double ppmerr;
static uint32_t ringbuf[RING_WORDS];
static uint64_t filled;                 // 書き込み済みのワード数

static int sample(uint64_t i) {
    double t = (i + ph + (rand() / (double)RAND_MAX - .5) * .5) / (3 * (1 + ppmerr * 1e-6));
    int k = t < 0 ? 0 : (int)t;
    return k < nlev ? lev[k] : (k & 1);
}

static void fill(void) {                // 現在時刻までのサンプルをリングへ
    uint64_t want = (uint64_t)(vt * 375 / 32);
    while (filled < want) {
        uint32_t w = 0;
        for (int b = 0; b < 32; b++) {
            int v = sample(filled * 32 + b);
            w |= (uint32_t)v << b;
        }
        ringbuf[filled % RING_WORDS] = w;
        filled++;
    }
}
#define ring32(i) ringbuf[(i) % RING_WORDS]
static uint32_t ring_mark(uint64_t *us) {
    vt += 0.06;
    fill();
    *us = (uint64_t)vt;
    return filled % RING_WORDS;
}
#include "rxring.h"

// decode.S の代わり (同じ処理の C 版)。処理時間は 1 ワード 108 クロックとみなす
int fx_decode(fx_ctx_t *c, const uint32_t *w, int n) {
    static rx_dec_t d;
    d.acc = c->acc; d.nbits = c->nbits; d.state = c->state_off >> 10; d.prev = c->prev;
    d.sync = 1; d.len = 0;
    int end = 0;
    for (int i = 0; i < n && !end; i++) {
        vt += 0.29;
        for (int b = 0; b < 4 && !end; b++) end = rx_feed(&d, w[i] >> (8 * b));
    }
    memcpy(c->dst, d.raw, d.len);
    c->dst += d.len;
    c->acc = d.acc; c->nbits = d.nbits; c->state_off = d.state << 10; c->prev = d.prev;
    return end;
}

static int lv;
static void bit(int b) { lv ^= b; assert(nlev < MAXBITS); lev[nlev++] = lv; }
static void gap(int bits) { while (bits--) bit(1); }
static double put(int len, int mine, uint32_t id) {     // 先頭の時刻を返す
    uint8_t f[1514]; uint32_t b[520];
    // 乱数のほか、アイドルと紛らわしい並び (0x00, 0x55, 0xFF の連続) も使う
    static const uint8_t fillv[] = { 0x00, 0x55, 0xFF };
    int kind = rand() % 6;
    for (int i = 0; i < len; i++) f[i] = kind < 3 ? fillv[kind] : rand();
    memcpy(f, my_mac, 6);
    if (!mine) f[5] ^= 1;
    memcpy(f + 14, &id, 4);
    double t = nlev * 0.008;
    int w = tx_encode(b, f, len), bits = (8 + len + 4 + 1) * 10;    // 終端記号まで
    (void)w;
    for (int i = 0; i < bits; i++) bit(b[i / 32] >> (31 - i % 32) & 1);
    return t;
}

enum { N = 500 };
static double sent[N];

static void run(const char *name, int minlen, int maxlen, int mingap, int maxgap, int foreign,
                double loop_max, double proc, int allow) {
    nlev = 0; lv = 0; vt = 0; filled = 0;
    memset(&rxr, 0, sizeof rxr);
    ph = rand() / (double)RAND_MAX; ppmerr = (rand() % 201) - 100;
    gap(3000);
    for (int i = 0; i < N; i++) {
        if (foreign == 3) {     // 処理の重いフレーム (Web など) の直後に、最大長フレームが続く
            if (i % 2 == 0) { sent[i] = put(300, 1, i); gap(96 + rand() % 20000); }
            else { sent[i] = put(1514, 1, i); gap(200000); }
            continue;
        }
        if (foreign == 2) {     // 自分宛ての最大長フレームの直後に、短いフレームが続く
            if (i % 2 == 0) { sent[i] = put(1514, 1, i); gap(96 + rand() % 60000); continue; }
        } else if (foreign) { put(60 + rand() % 1455, 0, 0); gap(96); }
        sent[i] = put(minlen + rand() % (maxlen - minlen + 1), 1, i);
        gap(mingap + rand() % (maxgap - mingap + 1));
    }
    gap(200000);
    rx_resync();
    int next = 0, miss = 0, bad = 0, dup = 0;
    double emin = 1e9, emax = -1e9, end = nlev * 0.008 - 100;
    while (vt < end) {
        uint64_t us;
        int r = rx_poll(&us);
        if (r == RX_END) {
            const uint8_t *f;
            int len = rx_frame(&rx.d, &f);
            if (!len) bad++;
            else {
                uint32_t id; memcpy(&id, f + 14, 4);
                if ((int)id < next) dup++;
                miss += (int)id - next; next = id + 1;
                double e = us - sent[id] * (1 + ppmerr * 1e-6);
                emin = fmin(emin, e); emax = fmax(emax, e);
                if (foreign == 3 && len < 1000) vt += 850;
                vt += len > 1000 && proc < 200 && foreign == 2 ? proc + 220 : proc;
            }
        }
        // メインループの他の処理。ときどき遅れるが、続けては起きないものとする
        static int busy;
        busy = !busy && rand() % 8 == 0;
        vt += 1 + busy * loop_max * rand() / RAND_MAX;
        fill();
    }
    miss += N - next;
    printf("%-34s missed %d/%d bad %d dup %d lost %u  time error %.2f..%.2f us\n",
           name, miss, N, bad, dup, rxr.lost, emin, emax);
    assert(!bad && !dup && miss <= allow && emin > -1.2 && emax < 1.2);
}

int main(void) {
    codec_init();
    lev = malloc(MAXBITS);
    setvbuf(stdout, NULL, _IONBF, 0);
    //                                   長さ     間隔[bit]  他宛 遅れ 処理 許容
    if (getenv("SEED")) srand(atoi(getenv("SEED")));
    run("short frames",                  60, 200, 20000, 40000, 0, 5, 80, 0);
    run("slow main loop (300us)",        60, 200, 50000, 60000, 0, 300, 80, 0);
    run("pairs with minimum gap",        60, 60, 96, 30000, 0, 5, 40, N / 50);
    run("after a foreign frame",         60, 200, 20000, 30000, 1, 5, 80, 0);
    run("short frame after a long one",  60, 200, 90000, 100000, 2, 60, 80, 0);
    run("long frame after heavy work",  0, 0, 0, 0, 3, 60, 150, 0);
    run("max length",                    1514, 1514, 90000, 100000, 0, 20, 150, 0);
    puts("rx ok");
    return 0;
}
