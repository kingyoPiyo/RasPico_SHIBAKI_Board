// GPS の出力を TCP で中継する (u-center などから tcp://<IP>:2000 でつなぐ)
//
// UART で受信したバイト列をそのまま送る。同時に接続できるのは 1 台だけで、2 台目は断る。
//
// 相手から届いたデータは、ふだんは受け取った返事 (ACK) だけして捨てる (読み取り専用)。
// Web 画面のボタンで許可したときだけ GPS へ送る。許可は「今の接続」に対するもので、
// 切断するか、GT_ALLOW_MS の間何も書き込まなければ取り消される。
//
// Web 画面用の簡易 TCP (tcp_input) と違い、つなぎっぱなしで使うため、
// 送ったデータの保存、再送、相手の受信可能量の管理を行う。
//
// データの流れ
//   gt_put()   1 バイト受信するたびに呼ぶ -> buf[] にためる
//   gt_poll()  1ms ごとに呼ぶ -> たまった分を送る。応答がなければ再送する
//   gt_input() 相手からのセグメントを処理する。許可中ならデータを cmd[] にためる
//   gt_get()   cmd[] から 1 バイト取り出す -> main.c が GPS へ送る
// in, nxt, una, top は「接続してからの通算バイト数」で、una <= nxt <= top <= in。
//
// net.h の途中で include される。単独では使えない。
#pragma once

#ifndef GPS_TCP_PORT
#define GPS_TCP_PORT    2000            // 待ち受けるポート。0 にすると機能を止める
#endif
#define GT_BUF          8192            // 送信待ちと再送用のバッファ (2 のべき乗)
#define GT_CMD          4096            // GPS へ送る前にためるバッファ (2 のべき乗)
#define GT_ALLOW_MS     600000          // 書き込みがこの時間なければ、許可を取り消す
#define GT_FLUSH_MS     20              // この時間たまったら、少なくても送る
#define GT_RTO_MS       400             // 返事がないとき再送するまでの時間 (以後 2 倍ずつ)
#define GT_TRIES        8               // この回数続けて返事がなければ切断する
#define GT_IDLE_MS      30000           // 無通信がこれだけ続いたら、相手の生存を確かめる

enum { GT_CLOSED, GT_SYN, GT_OPEN, GT_LAST };   // 待ち受け, 接続処理中, 接続中, 切断処理中

static struct {
    int st;
    uint32_t ip;                        // 相手
    uint16_t port, mss;                 // mss = 1 セグメントで送れる最大バイト数
    uint8_t mac[6];
    uint32_t iss, rcv, wnd;             // 自分の開始番号, 次に受け取る番号, 相手の空き容量
    uint32_t in, nxt, una, top;         // ためた, 次に送る, 返事が来た, 送った最大の位置
    uint64_t last_rx, last_tx, last_ka, oldest;
    uint32_t rto;
    int tries;
    uint32_t sent, dropped, ignored;    // 統計: 送信, 溢れて捨てた, 相手から届いて捨てた
    uint8_t buf[GT_BUF];
    // GPS への書き込み
    int allow;                          // 1 = 許可中
    int win;                            // 最後に相手へ伝えた空き容量
    uint32_t cin, cout, written;        // ためた, 取り出した, GPS へ送った合計
    uint64_t last_cmd;                  // 最後に書き込みがあった (許可した) 時刻
    uint8_t cmd[GT_CMD];
} gt;

// 書き込みを許可 (on = 1) または禁止する。接続がないときの許可は断って 0 を返す。
static int gt_allow(int on, uint64_t now) {
    if (on && gt.st != GT_OPEN) return 0;
    if (on != gt.allow) NET_LOG("GPS write: %s", on ? "allowed" : "locked");
    if (!on || !gt.allow) gt.cin = gt.cout = 0;
    gt.allow = on;
    gt.last_cmd = now;
    return 1;
}

static int gt_get(uint8_t *c) {
    if (!gt.allow || gt.cin == gt.cout) return 0;
    *c = gt.cmd[gt.cout++ & (GT_CMD - 1)];
    gt.written++;
    return 1;
}

// 相手に伝える空き容量。禁止中は届いた分をすぐ捨てるので、いつも空いている
static int gt_room(void) { return gt.allow ? GT_CMD - (gt.cin - gt.cout) : GT_CMD; }

static void gt_close(const char *why) {
    gt_allow(0, 0);
    if (gt.st >= GT_OPEN) NET_LOG("GPS TCP: closed (%s)", why);
    gt.st = GT_CLOSED;
}

static void gt_put(uint8_t c, uint64_t now) {
    if (gt.st != GT_OPEN) return;
    if (gt.in - gt.una == GT_BUF) { gt.dropped++; return; }
    if (gt.in == gt.nxt) gt.oldest = now;
    gt.buf[gt.in++ & (GT_BUF - 1)] = c;
}

// 位置 pos から len バイトを送るセグメントを作る
static int gt_seg(uint8_t *tx, int flags, uint32_t pos, int len) {
    for (int i = 0; i < len; i++) tx[54 + i] = gt.buf[(pos + i) & (GT_BUF - 1)];
    gt.win = gt_room();
    return tcp_send(tx, gt.mac, gt.ip, GPS_TCP_PORT, gt.port, gt.iss + 1 + pos, gt.rcv,
                    flags, gt.win, 20, len);
}

// 接続開始の返事 (SYN+ACK)。受け取れる最大長 1460 を伝える
static int gt_synack(uint8_t *tx) {
    uint8_t *o = tx + 54;
    o[0] = 2; o[1] = 4; put16(o + 2, 1460);
    return tcp_send(tx, gt.mac, gt.ip, GPS_TCP_PORT, gt.port, gt.iss, gt.rcv, 0x12,
                    GT_CMD, 24, 0);
}

static int gt_poll(uint64_t now, uint8_t *tx) {
    if (gt.st == GT_CLOSED) return 0;
    if (!net.ip) { gt_close("no address"); return 0; }
    if (gt.st != GT_OPEN) {                             // SYN+ACK や FIN の再送
        if (now - gt.last_tx < 1000) return 0;
        if (++gt.tries > 4) { gt_close("timeout"); return 0; }
        gt.last_tx = now;
        return gt.st == GT_SYN ? gt_synack(tx) : gt_seg(tx, 0x11, gt.nxt, 0);
    }
    if (gt.allow && now - gt.last_cmd >= GT_ALLOW_MS) gt_allow(0, now);
    if (gt.nxt != gt.una && now - gt.last_tx >= gt.rto) {
        // 返事がない: まだ返事の来ていない所まで戻って送り直す
        if (++gt.tries > GT_TRIES) {
            int n = gt_seg(tx, 0x14, gt.nxt, 0);        // RST
            gt_close("no response");
            return n;
        }
        gt.nxt = gt.una;
        gt.rto = gt.rto * 2 > 3000 ? 3000 : gt.rto * 2;
    }
    uint32_t wait = gt.in - gt.nxt, flying = gt.nxt - gt.una;
    uint32_t room = gt.wnd > flying ? gt.wnd - flying : 0, n = wait;
    if (n > gt.mss) n = gt.mss;
    if (n > room) n = room;
    if (!n && wait && !flying && now - gt.last_tx >= 1000) n = 1;   // 空きができたか探る
    if (n && (n == gt.mss || wait >= 512 || now - gt.oldest >= GT_FLUSH_MS)) {
        int len = gt_seg(tx, 0x18, gt.nxt, n);
        if (!flying) gt.last_tx = now;
        gt.nxt += n;
        if ((int32_t)(gt.nxt - gt.top) > 0) { gt.sent += gt.nxt - gt.top; gt.top = gt.nxt; }
        gt.oldest = now;
        return len;
    }
    if (gt.win < 1460 && gt_room() >= GT_CMD / 2)       // cmd[] が空いたことを知らせる
        return gt_seg(tx, 0x10, gt.nxt, 0);
    if (now - gt.last_rx >= GT_IDLE_MS && now - gt.last_ka >= 5000) {
        if (now - gt.last_rx >= GT_IDLE_MS * 2) { gt_close("idle"); return 0; }
        gt.last_ka = now;
        return gt_seg(tx, 0x10, gt.nxt - 1, 0);         // 生存確認 (1 つ前の番号で ACK)
    }
    return 0;
}

// rx はフレーム全体、h は TCP ヘッダ (len バイト)
static int gt_input(const uint8_t *rx, const uint8_t *h, int len, uint32_t src, uint8_t *tx,
                    uint64_t now) {
    if (len < 20) return 0;
    int off = (h[12] >> 4) * 4, flags = h[13], dlen = len - off;
    if (off < 20 || dlen < 0) return 0;
    uint32_t seq = be32(h + 4), ack = be32(h + 8);
    uint16_t port = be16(h);
    int same = gt.st && gt.ip == src && gt.port == port;

    if (flags & 0x04) {                                             // RST
        if (same && seq == gt.rcv) gt_close("reset by peer");
        return 0;
    }
    if (flags & 0x02) {                                             // SYN
        if (!same && (gt.st == GT_SYN || gt.st == GT_OPEN))         // 2 台目は断る
            return tcp_send(tx, rx + 6, src, GPS_TCP_PORT, port, 0, seq + 1, 0x14, 0, 20, 0);
        if (same && gt.st == GT_OPEN) gt_close("reconnect");
        gt.ip = src; gt.port = port; memcpy(gt.mac, rx + 6, 6);
        gt.mss = 536;
        for (int i = 20; i + 1 < off && h[i]; ) {                   // 相手の最大長を読む
            if (h[i] == 1) { i++; continue; }
            if (h[i + 1] < 2) break;
            if (h[i] == 2 && h[i + 1] == 4 && i + 4 <= off) gt.mss = be16(h + i + 2);
            i += h[i + 1];
        }
        if (gt.mss > 1460) gt.mss = 1460;
        if (gt.mss < 64) gt.mss = 64;
        gt.iss = net_rand(); gt.rcv = seq + 1; gt.win = GT_CMD; gt.wnd = be16(h + 14);
        gt.in = gt.nxt = gt.una = gt.top = 0;
        gt.tries = 0; gt.rto = GT_RTO_MS;
        gt.last_rx = gt.last_tx = gt.last_ka = now;
        gt.st = GT_SYN;
        return gt_synack(tx);
    }
    if (!same)                                                      // 知らない接続
        return (flags & 0x10)
            ? tcp_send(tx, rx + 6, src, GPS_TCP_PORT, port, ack, 0, 0x04, 0, 20, 0) : 0;
    if (!(flags & 0x10)) return 0;
    gt.last_rx = now;

    uint32_t a = ack - (gt.iss + 1);                                // 返事が来た位置
    if (gt.st == GT_SYN) {
        if (a) return gt_seg(tx, 0x04, a, 0);
        gt.st = GT_OPEN;
        gt.tries = 0;
        NET_LOG("GPS TCP: connected from %s", ip_str(src));
    }
    if (gt.st == GT_LAST) {
        if (a == gt.nxt + 1) { gt.st = GT_CLOSED; return 0; }
        return (flags & 1) ? gt_seg(tx, 0x11, gt.nxt, 0) : 0;       // FIN が再送された
    }
    if (a - gt.una <= gt.top - gt.una) {
        if (a != gt.una) {
            gt.una = a;
            if ((int32_t)(a - gt.nxt) > 0) gt.nxt = a;
            gt.last_tx = now;
            gt.rto = GT_RTO_MS;
        }
        gt.wnd = be16(h + 14);
        gt.tries = 0;
    }
    if (dlen || (flags & 1)) {
        uint32_t skip = gt.rcv - seq;                               // 受け取り済みの分
        if (skip <= (uint32_t)dlen) {
            int n = dlen - skip, room = gt_room();
            const uint8_t *p = h + off + skip;
            if (gt.allow) {
                // 入る分だけ受け取る。残りは相手が送り直す
                if (n > room) { n = room; flags &= ~1; }
                for (int i = 0; i < n; i++) gt.cmd[gt.cin++ & (GT_CMD - 1)] = p[i];
                if (n) gt.last_cmd = now;
            } else {
                gt.ignored += n;                                    // 許可がない: 捨てる
            }
            gt.rcv += n;
            if (flags & 1) {                                        // 相手が切断した
                gt.rcv++;
                gt_close("by client");
                gt.st = GT_LAST;
                gt.tries = 0; gt.last_tx = now;
                return gt_seg(tx, 0x11, gt.nxt, 0);
            }
        }
        return gt_seg(tx, 0x10, gt.nxt, 0);
    }
    if (seq == gt.rcv - 1) return gt_seg(tx, 0x10, gt.nxt, 0);      // 相手からの生存確認
    return 0;
}
