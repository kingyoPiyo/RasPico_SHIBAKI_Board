// 符号化と復号の PC 上テスト (codec.h)
//  乱数のフレームを符号化し、クロック誤差とジッタを加えた波形にして復号する。
//  最後に "codec 成功数/総数" を表示する。アセンブラ版 (decode.S) は対象外。
// 実行: gcc -O2 -I.. test_codec.c -o test_codec && ./test_codec
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "codec.h"
#include <string.h>
static uint8_t smp[60000]; static uint32_t tb[520]; static rx_dec_t d;
static int bits[40000];
// 符号化 -> NRZI -> 3 倍サンプリング (誤差 ppm とジッタ付き) -> 復号
static int loop(const uint8_t *f, int n, double ppm, int verify) {
    int w = tx_encode(tb, f, n), nb = 0, lv = 0;
    for (int i = 0; i < 300; i++) bits[nb++] = lv ^= 1;
    for (int i = 0; i < w * 32; i++) bits[nb++] = lv ^= (tb[i/32] >> (31 - i%32)) & 1;
    for (int i = 0; i < 300; i++) bits[nb++] = lv ^= 1;
    double spb = 3 * (1 + ppm * 1e-6), ph = rand() / (double)RAND_MAX;
    memset(smp, 0, sizeof smp);
    int ns = 0;
    for (;; ns++) {
        double t = (ns + ph + (rand() / (double)RAND_MAX - .5) * .6) / spb;
        if (t >= nb) break;
        if (bits[t < 0 ? 0 : (int)t]) smp[ns/8] |= 1 << (ns%8);
    }
    rx_reset(&d);
    for (int i = 0; i < ns/8; i++)
        if (rx_feed(&d, smp[i])) {
            const uint8_t *r; int l = rx_frame(&d, &r);
            return l == n && (!verify || !memcmp(r, f, n));
        }
    return 0;
}
int main(void) {
    codec_init();
    static uint8_t f[1600];
    int ok = 0, tot = 0;
    for (int i = 0; i < 3000; i++) {
        int n = i % 10 ? 60 + rand() % 300 : 1514;
        for (int j = 0; j < n; j++) f[j] = rand();
        ok += loop(f, n, (i % 5 - 2) * 100.0, 1); tot++;
    }
    printf("codec %d/%d\n", ok, tot);
    return ok != tot;
}
