// GPS の TCP 中継の PC 上テスト (gps_tcp.h)
//  相手の動作を 1 セグメントずつ模擬し、接続、再送、2 台目の拒否、
//  相手が突然消えたときの切断、書き込みの許可などを確認する。すべて通れば "gps_tcp ok" と表示する。
// 実行: gcc -I.. test_gps_tcp.c -o test_gps_tcp && ./test_gps_tcp
#define NET_LOG(...) ((void)0)
#include <assert.h>
#include "net.h"

static uint8_t rx[1600], tx[1600];
static uint32_t cseq;                       // 相手側の番号

static int from(uint32_t ip, int port, int flags, uint32_t ack, const char *data, uint64_t ms) {
    static const uint8_t mac[6] = { 0xaa, 1, 2, 3, 4, 5 };
    int n = strlen(data), type;
    uint8_t *h = rx + 14, *t = rx + 34;
    eth_header(rx, my_mac, 0x0800); memcpy(rx + 6, mac, 6);
    memset(h, 0, 40);
    h[0] = 0x45; put16(h + 2, 40 + n); h[9] = 6; put32(h + 12, ip); put32(h + 16, net.ip);
    put16(t, port); put16(t + 2, GPS_TCP_PORT); put32(t + 4, cseq); put32(t + 8, ack);
    t[12] = 0x50; t[13] = flags; put16(t + 14, 4000);
    memcpy(rx + 54, data, n);
    memset(rx + 54 + n, 0, 8);
    cseq += n + !!(flags & 3);
    return net_handle(rx, 54 + n < 60 ? 60 : 54 + n, tx, &type, ms * 1000);
}
static uint32_t open_(uint32_t ip, int port, uint64_t ms) {     // 戻り値: 最初のデータの番号
    assert(from(ip, port, 0x02, 0, "", ms) && tx[47] == 0x12);
    uint32_t s = be32(tx + 38) + 1;
    assert(!from(ip, port, 0x10, s, "", ms) && gt.st == GT_OPEN);
    return s;
}
static void feed(const char *p, uint64_t ms) { while (*p) gt_put(*p++, ms); }

static int action(const char *s) { return web_action(s, strlen(s)); }

int main(void) {
    net.ip = 0xC0A82576;
    feed("ignored", 0);                                         // 接続前のデータは送らない
    uint32_t s = open_(1, 1000, 10);
    feed("$GPRMC", 20);
    assert(!gt_poll(30, tx));                                   // 少しためてから送る
    assert(gt_poll(40, tx) && be32(tx + 38) == s && !memcmp(tx + 54, "$GPRMC", 6));
    assert(!gt_poll(300, tx));
    assert(gt_poll(440, tx) && be32(tx + 38) == s);             // 返事がないので再送
    assert(from(2, 2000, 0x02, 0, "", 450) && tx[47] == 0x14 && gt.ip == 1);   // 2 台目は拒否
    cseq = gt.rcv;
    assert(!from(1, 1000, 0x10, s + 6, "", 460) && gt.una == 6);
    assert(from(1, 1000, 0x18, s + 6, "\xb5""bcfg", 470) && tx[47] == 0x10 && gt.ignored == 5);
    assert(be32(tx + 42) == cseq);                              // 受け取った返事はする
    assert(from(1, 1000, 0x11, s + 6, "", 480) && tx[47] == 0x11 && gt.st == GT_LAST);
    assert(!from(1, 1000, 0x10, s + 7, "", 490) && gt.st == GT_CLOSED);

    // ---- 書き込み ----
    uint8_t c;
    assert(!gt_allow(1, 500));                                  // 接続がなければ許可できない
    s = open_(1, 1003, 500);
    from(1, 1003, 0x18, s, "AAA", 510);
    assert(!gt_get(&c));                                        // 許可前の分は届かない
    assert(gt_allow(1, 520) && !gt_get(&c));
    from(1, 1003, 0x18, s, "BC", 530);
    cseq -= 2;
    from(1, 1003, 0x18, s, "BCD", 540);                         // 再送と新しい分が一緒に来た
    assert(gt_get(&c) && c == 'B' && gt_get(&c) && c == 'C' && gt_get(&c) && c == 'D');
    assert(!gt_get(&c) && gt.written == 3);
    // 満杯になったら空き容量を 0 と伝え、空いたら知らせる
    static char big[1001];
    memset(big, 'x', 1000);
    for (int i = 0; i < 5; i++) assert(from(1, 1003, 0x18, s, big, 550));
    assert(gt.cin - gt.cout == GT_CMD && be16(tx + 48) == 0 && !gt_poll(560, tx));
    assert(be32(tx + 42) == cseq - 5000 + GT_CMD);              // 入った分だけ受け取った
    for (int i = 0; i < GT_CMD / 2; i++) gt_get(&c);
    assert(gt_poll(570, tx) && be16(tx + 48) == GT_CMD / 2 && !gt_poll(571, tx));
    gt_allow(0, 580);
    assert(!gt_get(&c));                                        // 禁止したら残りも送らない
    gt_allow(1, 590);
    cseq = gt.rcv;
    from(1, 1003, 0x04, 0, "", 600);                            // 切断すると許可も消える
    assert(gt.st == GT_CLOSED && !gt.allow);
    s = open_(1, 1004, 610);
    assert(!gt.allow && gt_allow(1, 620));
    from(1, 1004, 0x10, s, "", 620 + GT_ALLOW_MS);
    gt_poll(620 + GT_ALLOW_MS, tx);                             // 長く使わなければ取り消す
    assert(gt.st == GT_OPEN && !gt.allow);
    gt_close("test");
    // Web からの許可は、専用のヘッダがある POST だけを受け付ける
    assert(action("POST /w HTTP/1.1\r\nX-Reset: 1\r\n") == 'w');
    assert(!action("POST /w HTTP/1.1\r\nHost: a.b.c.d\r\n"));
    assert(!action("GET /w HTTP/1.1\r\nX-Reset: 1\r\n\r\n"));

    // 相手が突然消えたら、しばらくして切断し、次の接続を受け付ける
    open_(1, 1001, 1000);
    feed("x", 1000);
    uint64_t t = 1000;
    for (; gt.st == GT_OPEN && t < 60000; t++) gt_poll(t, tx);
    assert(gt.st == GT_CLOSED && t < 25000);
    open_(2, 2001, 30000);
    for (t = 30000; gt.st == GT_OPEN && t < 200000; t++) gt_poll(t, tx);    // データもない場合
    assert(gt.st == GT_CLOSED && t <= 90001);
    open_(1, 1002, 100000);
    net_link_up(100001);                                        // リンク断で切断
    assert(gt.st == GT_CLOSED);
    puts("gps_tcp ok");
    return 0;
}
