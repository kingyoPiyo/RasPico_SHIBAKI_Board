// 受信データの段階的な復号
//
// 届いたサンプルを少しずつ rx_process() に渡すと、次の順に処理が進む。
//   phase 0: アイドルを 32 サンプル単位で読み飛ばす (高速)
//   phase 1: 開始記号 J/K を探す (C, codec.h の rx_feed)
//   phase 2: 本体を復号する (アセンブラ, decode.S)。宛先 MAC が揃ったら判定
//   phase 3: 自分宛てと確定した後の続き
#pragma once
#include "codec.h"

// fx_decode() との受け渡し用。decode.S がオフセット値で直接参照しているので、
// メンバの順番や型を変えるときは decode.S も直すこと。
typedef struct {
    uint32_t acc, nbits;        // 復号済みでまだバイトになっていないビットと、その数
    const uint32_t *lut;        // nrzi_lut の先頭
    uint32_t state_off, prev;   // 表の中の現在位置 (状態 << 10), 直前のサンプル
    uint8_t *dst, *limit;       // 書き込み先と上限
    const int16_t *dec;         // dec10 の先頭
} fx_ctx_t;

int fx_decode(fx_ctx_t *c, const uint32_t *words, int nwords);

// RX_MORE = 続きが必要, RX_END = 終端まで来た, RX_DROP = 不要なフレーム
enum { RX_MORE, RX_END, RX_DROP };

typedef struct {
    int pos, phase, start;      // 次に読むワード, 段階, アイドルでなくなった位置
    rx_dec_t d;                 // 結果は d.raw / d.len に入る
    uint8_t pad[16];            // fx_decode が上限を少し超えたときの余白
    fx_ctx_t c;
} rx_t;

#define HUNT_WORDS  64          // この範囲に J/K がなければあきらめる
#define CHUNK_WORDS 16          // 一度に復号するワード数

static inline void rx_start(rx_t *r) {
    r->pos = 0; r->phase = 0;
    rx_reset(&r->d);
}

// 32 サンプルがアイドルだけなら 1 を返す。
// アイドルは約 3 (2 - 4) サンプルごとに反転する。データの中には 0 が必ず混じり、
// そこでは約 6 (5 - 7) サンプル変化しない。そこで「間隔が 5 サンプル以上の所」が
// なければアイドルとみなす。
// e は変化した位置、t は「その位置を含む直近 4 サンプルに変化あり」。
// 1 ワードだけでは偶然アイドルに見えることがあるので、フレームの終わりを
// 判断するときは 2 ワード続けて調べること (rxring.h の rx_idle2)。
// 逆にアイドルを誤ってデータと判断しても、開始記号が見つからず読み飛ばすだけで済む。
static inline int word_is_idle(uint32_t w, uint32_t prev_word) {
    uint32_t e = w ^ ((w << 1) | (prev_word >> 31));
    uint32_t t = e | (e << 1);
    t |= t << 2;
    return (~t >> 3) == 0;
}

// 自分宛てかブロードキャストなら 1。
// raw[] はプリアンブル 6 + SFD 1 + 宛先 MAC 6 の順に並んでいる。
// マルチキャストも受けたい場合は、ここに条件を追加する。
static inline int rx_wanted(const rx_t *r, const uint8_t *my) {
    const uint8_t *m = r->d.raw + 7;            // SFD の次が宛先 MAC
    if (r->d.raw[6] != 0xD5) return 1;          // 並びが違うときは rx_frame() に任せる
    if ((m[0] & m[1] & m[2] & m[3] & m[4] & m[5]) == 0xff) return 1;
    for (int i = 0; i < 6; i++)
        if (m[i] != my[i]) return 0;
    return 1;
}

// buf[0..avail) までの復号を進める。
// RX_MORE が返ったら、avail を増やして同じ buf で呼び直す。
static int rx_process(rx_t *r, const uint32_t *buf, int avail, const uint8_t *my) {
    if (r->phase == 0) {                        // アイドルを読み飛ばす
        if (r->pos == 0) r->pos = 1;
        while (r->pos < avail && word_is_idle(buf[r->pos], buf[r->pos - 1]))
            r->pos++;
        if (r->pos >= avail) return RX_MORE;
        r->start = r->pos;
        // 開始記号の始まりを逃さないよう、2 ワード戻って探し始める
        r->pos = r->pos > 2 ? r->pos - 2 : 0;
        r->d.prev = r->pos ? buf[r->pos - 1] >> 31 : 0;
        r->phase = 1;
    }
    if (r->phase == 1) {                        // J/K を 1 バイトずつ探す
        while (r->pos < avail) {
            uint32_t w = buf[r->pos++];
            int end = 0;
            for (int i = 0; i < 4 && !end; i++, w >>= 8)
                end = rx_feed(&r->d, w);
            if (end) return RX_END;
            if (r->d.sync) {
                // 見つかったので、途中の状態をアセンブラ版へ引き継ぐ
                r->c.acc = r->d.acc;
                r->c.nbits = r->d.nbits;
                r->c.lut = &nrzi_lut[0][0];
                r->c.state_off = r->d.state << 10;
                r->c.prev = r->d.prev;
                r->c.dst = r->d.raw + r->d.len;
                r->c.limit = r->d.raw + RAW_MAX - 8;
                r->c.dec = dec10;
                r->phase = 2;
                break;
            }
            if (r->pos > r->start + HUNT_WORDS) return RX_DROP;
        }
    }
    if (r->phase >= 2) {
        while (r->pos < avail) {
            int n = avail - r->pos;
            if (n > CHUNK_WORDS) n = CHUNK_WORDS;
            int end = fx_decode(&r->c, buf + r->pos, n);
            r->pos += n;
            r->d.len = r->c.dst - r->d.raw;
            // 宛先 MAC まで復号できた時点で、不要なら打ち切る
            if (r->phase == 2 && r->d.len >= 13) {
                if (!rx_wanted(r, my)) return RX_DROP;
                r->phase = 3;
            }
            if (end) return RX_END;
        }
    }
    return RX_MORE;
}
