// リングバッファからのフレームの取り出し
//
// 受信サンプルは DMA が ring[] に書き続けている (64KB, 約 1.4ms で一周)。
// rx_poll() はそこから届いた順にフレームを探し、1 回に 1 フレームずつ復号する。
// 信号の有無を知らせる割り込みは使わず、常にバッファの中身を見て判断する。
// 処理中に次のフレームが届いても、上書きされる前なら次の呼び出しで取り出せる。
//
// 位置はすべてワード単位 (1 ワード = 32 サンプル = 約 85ns)。
//
// ハードウェアに関わる次のものは、include する前に用意しておく
// (main.c が本物を、test/test_rx.c が模擬したものを定義している)。
//   RING_WORDS, ring32(i)   リングの大きさと i 番目のワード
//   ring_mark(&us)          書き込み位置と、その時刻 [us] を同時に返す
#pragma once
#include "rx.h"

#define RX_NONE         (-1)            // rx_poll(): フレームなし
#define RX_LAG_MAX_US   1300            // これ以上遅れたら、古い部分は上書きされたとみなす
#define RX_KEEP_US      1240            // そのとき、残っているものとして調べ直す範囲
#define SNAP_WORDS      1600            // 最大長フレーム (約 1430 ワード) より長く

static rx_t rx;                         // 復号結果 (rx.d.raw, rx.d.len)
static uint32_t snap[SNAP_WORDS];       // 復号中に上書きされないようコピーする場所

static struct {
    int idle;                           // pos はアイドルの中にある (0 = フレームの途中)
    uint32_t pos;                       // 次に調べる位置
    uint64_t pos_us;                    // pos が受信された時刻
    uint32_t lost;                      // 処理が間に合わず、一部を読み飛ばした回数
    uint32_t lag_max;                   // 受信してから調べるまでの遅れの最大 [us]
    uint32_t lag_ping;                  // 同上。前回の ping 以降 (ロスの調査用)
    uint32_t miss;                      // 信号はあるのに開始記号が見つからなかった回数
} rxr;

#define RX_WRAP(i) ((i) & (RING_WORDS - 1))

// words ワードの長さ [us]
static inline uint32_t rx_words_us(uint32_t words) { return words * 32 / 375; }

static inline int rx_idle1(uint32_t p) { return word_is_idle(ring32(p), ring32(p - 1)); }

// p からの 2 ワードがアイドルか。データの中には 1 が 9 個以上続く所がないので、
// 2 ワード (約 21 ビット) 調べれば、フレームの途中と確実に区別できる。
static inline int rx_idle2(uint32_t p) { return rx_idle1(p) && rx_idle1(p + 1); }

// start (アイドルの中) から 1 フレームを復号する。
// 届いた分をまず snap[] へコピーし、その合間に少しずつ復号する。
// *end に続きを調べる位置、*us にフレームの先頭を受信した時刻を入れる。
static int rx_receive(uint32_t start, uint32_t *end, uint64_t *us) {
    uint64_t t;
    uint32_t wr0 = ring_mark(&t), wr = wr0;
    int n = 0, r;
    rx_start(&rx);
    while (true) {
        while (RX_WRAP(start + n) != wr && n < SNAP_WORDS) {
            snap[n] = ring32(start + n);
            n++;
        }
        // 一度に復号する量を制限し、コピーが遅れないようにする
        int avail = rx.pos + 4 * CHUNK_WORDS;
        if (avail > n) avail = n;
        r = rx_process(&rx, snap, avail, my_mac);
        if (r != RX_MORE) break;
        if (n == SNAP_WORDS && rx.pos >= n) { r = RX_DROP; break; }
        uint64_t dummy;
        wr = ring_mark(&dummy);
    }
    // フレームは rx.pos より最大 1 チャンク手前で終わっている。次のフレームを
    // 見落とさないようそこまで戻るが、同じフレームをもう一度拾わない位置にする。
    int e = rx.pos - CHUNK_WORDS;
    if (e < rx.start + 8) e = rx.start + 8;
    *end = RX_WRAP(start + e);
    // 位置から受信時刻を逆算する。割り込みの遅れに影響されない
    *us = t - rx_words_us(RX_WRAP(wr0 - (start + rx.start)));
    rxr.pos_us = *us + rx_words_us(e - rx.start);       // *end の時刻 (遅れの判定用)
    return r;
}

// 走査を最初からやり直す (リンク断などで、それまでの内容が無意味になったとき)
static void rx_resync(void) {
    uint64_t t;
    rxr.pos = RX_WRAP(ring_mark(&t) - 4);
    rxr.pos_us = t;
    rxr.idle = 0;
}

// メインループから毎回呼ぶ。
// 戻り値: RX_NONE = なし, RX_END = 終端まで復号した (rx.d を rx_frame() に渡す),
//         RX_DROP = 自分宛てでない / 復号できない
static int rx_poll(uint64_t *us) {
    uint64_t t;
    uint32_t wr = ring_mark(&t);
    uint32_t lag = t - rxr.pos_us;
    if (lag > rxr.lag_max) rxr.lag_max = lag;
    if (lag > rxr.lag_ping) rxr.lag_ping = lag;
    if (lag > RX_LAG_MAX_US) {
        // 遅れすぎて古い部分は上書きされた。残っている範囲だけでも調べる。
        // 途中のフレームから始まるかもしれないので、まずアイドルを探す。
        rxr.lost++;
        rxr.pos = RX_WRAP(wr - RX_KEEP_US * 375 / 32);
        rxr.pos_us = t - RX_KEEP_US;
        rxr.idle = 0;
    }

    // フレームの途中なら、次のアイドルまで飛ばす。フレーム間隔は最短 11 ワードなので
    // 4 ワードおきに調べればよい。
    while (!rxr.idle) {
        if (RX_WRAP(wr - rxr.pos) < 6) {        // 追いついた: 続きは次の呼び出しで
            rxr.pos_us = t - rx_words_us(RX_WRAP(wr - rxr.pos));
            return RX_NONE;
        }
        if (rx_idle2(rxr.pos)) rxr.idle = 1;
        else rxr.pos = RX_WRAP(rxr.pos + 4);
    }

    // アイドルが終わる所を探す。最短のフレームでも 67 ワードあるので、16 ワードおきに
    // 調べれば見落とさない。書き込み位置の近く (20 ワード = 約 1.7us) は次の呼び出しで調べる。
    while (true) {
        if (RX_WRAP(wr - rxr.pos) < 20) {
            rxr.pos_us = t - rx_words_us(RX_WRAP(wr - rxr.pos));
            return RX_NONE;
        }
        if (!rx_idle2(rxr.pos + 16)) break;
        rxr.pos = RX_WRAP(rxr.pos + 16);
    }

    uint32_t end;
    int r = rx_receive(rxr.pos, &end, us);
    if (r == RX_DROP && rx.phase < 2) rxr.miss++;
    rxr.pos = end;
    rxr.idle = 0;
    return r;
}
