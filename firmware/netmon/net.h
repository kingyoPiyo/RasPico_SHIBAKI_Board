// 小さな IPv4 プロトコル処理
//
// 対応: ARP, ICMP Echo, DHCP クライアント, DNS (A レコード), NTP クライアント,
//       NTP サーバ (GPS), 1 ページだけの HTTP サーバ, GPS の TCP 中継 (gps_tcp.h)
//
// 使い方 (main.c から呼ぶ関数)
//   net_link_up()  リンクがつながったとき
//   net_poll()     1ms ごと。タイマーで送るもの (DHCP, NTP など) を作る
//   net_handle()   フレームを受信したとき。応答があれば作る
// net_poll() と net_handle() は、送信フレーム (FCS なし) を tx に書いて長さを返す。
// 0 なら送るものはない。
//
// プロトコルを追加するには
//   受信に応答するだけなら net_handle() の UDP の分岐に追加し、udp_send() で返す。
//   UDP のデータは tx + 42 (Ethernet 14 + IP 20 + UDP 8) から書く。
//   自分から送るものは net_poll() に追加する。
//   1 回の呼び出しで返せるのは 1 フレームだけ。
//
// フレーム内の位置: 0 宛先 MAC, 6 送信元 MAC, 12 種別, 14 IP ヘッダ, 34 UDP/TCP
// ハードウェアに依存しないので、PC 上でもテストできる (test/test_net.c)。
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "gps.h"

// ログの出力先。main.c は画面のログ欄に差し替えている。
#ifndef NET_LOG
#define NET_LOG(...) (printf(__VA_ARGS__), printf("\n"))
#endif
#define NTP_PER_HOUR    20              // NTP の 1 時間あたりの上限 (手動同期を含む)

// ---- 設定。環境に合わせて変更する ----
#define HOSTNAME        "SHIBAKI"
#define NTP_SERVER      "ntp.nict.jp"
// 同期の周期 [秒]。NICT の上限 (平均 1 時間 20 回) を守るため 180 未満にしないこと
#define NTP_INTERVAL_S  256
#define NTP_RETRY_S     180             // 応答がなかったとき、次に試すまでの時間 [秒]
#define FALLBACK_MS     60000           // この時間 DHCP の応答がなければ FALLBACK_IP を使う [ms]

// MAC アドレス。先頭の 0x02 は「自分で決めたアドレス」の印。
// 同じ LAN で複数台使うときは、必ず違う値にすること。
static const uint8_t my_mac[6]     = { 0x02, 0x00, 0x00, 0x37, 0x00, 0xD2 };
static const uint8_t FALLBACK_IP[4] = { 192, 168, 37, 210 };
static const uint8_t BCAST[6]      = { 255, 255, 255, 255, 255, 255 };

// DHCP の状態: サーバを探す -> 要求中 -> 使用中 -> 更新中 -> 更新中 (全サーバ宛て)
enum { DH_DISCOVER, DH_REQUEST, DH_BOUND, DH_RENEW, DH_REBIND };
// NTP 同期の手順: 待機 -> DNS サーバの ARP -> DNS -> NTP サーバへの経路の ARP -> NTP
enum { TM_IDLE, TM_ARP_DNS, TM_DNS, TM_ARP_NTP, TM_NTP };

// NTP サーバを利用した相手の記録 (Web 画面用)
#define NTP_CLIENTS 10
typedef struct { uint32_t ip, count; uint64_t last_us; } ntp_client_t;

typedef struct {
    uint32_t ip, mask, gw, dns;         // 自分の設定 (CPU のバイト順, 0 = なし)
    // DHCP (時刻はすべて起動からの ms)
    int dh;                             // DH_xxx
    uint32_t xid, offer, server, retry_s;
    uint8_t server_mac[6];
    uint64_t dh_next, t1, t2, expire, start;
    // DNS / NTP クライアント
    int tm;                             // TM_xxx
    uint32_t ntp_ip, hop;               // NTP サーバ, 次の転送先 (同一 LAN かルータ)
    uint8_t hop_mac[6];
    uint16_t dns_id, dns_port;
    uint64_t tm_timeout, ntp_next, sent_us;
    uint32_t cookie;                    // 応答が自分の要求へのものか確かめる値
    // NTP で合わせた時計: 起動から sync_local [us] の時点が sync_unix [us]
    int synced, new_sync;
    int64_t sync_unix, offset_us;
    uint64_t sync_local;
    uint32_t rnd;
    // 回数制限: 直近 NTP_PER_HOUR 回の送信時刻 [ms + 1] (0 = 未使用)
    uint64_t hist[NTP_PER_HOUR], kod_until;
    int hist_pos;
    uint32_t acks;                      // DHCP ACK を受けた回数 (LED 用)
    int64_t vs_gps_us;                  // 最後の同期での NTP と GPS の差
    int vs_gps_valid;
    uint64_t tx_at_us;                  // NTP 応答を送り出す時刻
    uint32_t ntp_served, ntp_last_client, web_served;
    ntp_client_t clients[NTP_CLIENTS];
    int reset_req;                      // Web からカウンタのリセットを頼まれた
    uint32_t ping_src; uint16_t ping_id, ping_seq;  // 直前の ping (連番の抜けを調べる)
    uint32_t ping_gap;                  // 直前の ping との間で抜けた数
    uint64_t reboot_at;                 // この時刻 [us] に再起動する (0 = しない)
} net_t;

static net_t net = { .rnd = 0x5A17C0DE };

// ネットワークのバイト順 (上位が先) の読み書き
static inline uint16_t be16(const uint8_t *p) { return p[0] << 8 | p[1]; }
static inline uint32_t be32(const uint8_t *p) { return (uint32_t)be16(p) << 16 | be16(p + 2); }
static inline void put16(uint8_t *p, uint32_t v) { p[0] = v >> 8; p[1] = v; }
static inline void put32(uint8_t *p, uint32_t v) { put16(p, v >> 16); put16(p + 2, v); }

// 簡単な乱数 (xorshift)。ID の重複を避ける用途で、暗号には使えない。
static uint32_t net_rand(void) {
    uint32_t x = net.rnd;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return net.rnd = x;
}

// IP アドレスを文字列にする。4 つまで同時に使える (1 つの printf に並べられる)。
static const char *ip_str(uint32_t a) {
    static char s[4][16]; static int i;
    char *p = s[i = (i + 1) & 3];
    snprintf(p, 16, "%u.%u.%u.%u", (unsigned)(a >> 24), (unsigned)(a >> 16 & 255),
             (unsigned)(a >> 8 & 255), (unsigned)(a & 255));
    return p;
}

// IP / ICMP のチェックサム
static uint16_t ip_checksum(const uint8_t *p, int n) {
    uint32_t s = 0;
    for (int i = 0; i + 1 < n; i += 2) s += be16(p + i);
    if (n & 1) s += p[n-1] << 8;
    while (s >> 16) s = (s & 0xffff) + (s >> 16);
    return ~s;
}

// Ethernet の最小長 (FCS を除き 60 バイト) まで 0 で埋める
static int pad60(uint8_t *tx, int n) { while (n < 60) tx[n++] = 0; return n; }

// Ethernet ヘッダを書く (送信元は自分)
static void eth_header(uint8_t *tx, const uint8_t *dst, uint16_t type) {
    memcpy(tx, dst, 6); memcpy(tx + 6, my_mac, 6); put16(tx + 12, type);
}

// UDP パケットを完成させる。データ (len バイト) は先に tx + 42 へ書いておくこと。
static int udp_send(uint8_t *tx, const uint8_t *dmac, uint32_t sip, uint32_t dip,
                    uint16_t sport, uint16_t dport, int len) {
    uint8_t *ip = tx + 14, *u = ip + 20;
    eth_header(tx, dmac, 0x0800);
    memset(ip, 0, 20);
    ip[0] = 0x45; put16(ip + 2, 28 + len); ip[8] = 64; ip[9] = 17;
    put32(ip + 12, sip); put32(ip + 16, dip);
    put16(ip + 10, ip_checksum(ip, 20));
    put16(u, sport); put16(u + 2, dport); put16(u + 4, 8 + len);
    put16(u + 6, 0);                            // IPv4 ではチェックサムを省略できる
    return pad60(tx, 42 + len);
}

// target の MAC アドレスを問い合わせる
static int arp_request(uint8_t *tx, uint32_t target) {
    eth_header(tx, BCAST, 0x0806);
    uint8_t *a = tx + 14;
    put16(a, 1); put16(a + 2, 0x0800); a[4] = 6; a[5] = 4; put16(a + 6, 1);
    memcpy(a + 8, my_mac, 6); put32(a + 14, net.ip);
    memset(a + 18, 0, 6); put32(a + 24, target);
    return pad60(tx, 42);
}

// ---------------------------------------------------------------- DHCP クライアント
// DISCOVER -> OFFER -> REQUEST -> ACK の順に進み、期限の半分で更新する。
// type: 1 = DISCOVER, 3 = REQUEST。メッセージは固定部 240 バイト + オプション。
// 更新中 (RENEW / REBIND) は、今の IP アドレスを使って送る。
static int dhcp_send(uint8_t *tx, int type) {
    uint8_t *b = tx + 42, *o = b + 240;
    int renew = net.dh == DH_RENEW, rebind = net.dh == DH_REBIND;
    memset(b, 0, 300);
    b[0] = 1; b[1] = 1; b[2] = 6;
    put32(b + 4, net.xid);
    if (renew || rebind) put32(b + 12, net.ip);     // 使用中の IP アドレス
    else put16(b + 10, 0x8000);                     // 応答はブロードキャストで、と頼む
    memcpy(b + 28, my_mac, 6);
    put32(b + 236, 0x63825363);                     // DHCP の印
    // オプション: 番号, 長さ, 値 (53 種類, 12 ホスト名, 50 希望 IP, 54 サーバ, 55 欲しい情報)
    *o++ = 53; *o++ = 1; *o++ = type;
    *o++ = 12; *o++ = sizeof(HOSTNAME) - 1;
    memcpy(o, HOSTNAME, sizeof(HOSTNAME) - 1); o += sizeof(HOSTNAME) - 1;
    if (type == 3 && !renew && !rebind) {
        *o++ = 50; *o++ = 4; put32(o, net.offer); o += 4;
        *o++ = 54; *o++ = 4; put32(o, net.server); o += 4;
    }
    *o++ = 55; *o++ = 6;
    *o++ = 1; *o++ = 3; *o++ = 6; *o++ = 51; *o++ = 58; *o++ = 59;
    *o++ = 255;
    return udp_send(tx, renew ? net.server_mac : BCAST,
                    renew || rebind ? net.ip : 0, renew ? net.server : 0xffffffff,
                    68, 67, 300);
}

// 最初からやり直す (リンク復帰、期限切れ、拒否されたとき)
static void dhcp_restart(uint64_t now) {
    net.dh = DH_DISCOVER; net.xid = net_rand();
    net.ip = net.mask = net.gw = net.dns = 0;
    net.retry_s = 2; net.dh_next = now; net.start = now;
    net.tm = TM_IDLE;
}

// DHCP の応答を処理する。b は DHCP メッセージの先頭。
static int dhcp_input(const uint8_t *rx, const uint8_t *b, int len, uint64_t now, uint8_t *tx) {
    if (len < 240 || b[0] != 2 || be32(b + 4) != net.xid ||
        memcmp(b + 28, my_mac, 6) || be32(b + 236) != 0x63825363) return 0;
    int type = 0;
    uint32_t mask = 0, gw = 0, dns = 0, server = 0, lease = 3600, t1 = 0, t2 = 0;
    // オプションを順に読む (1 マスク, 3 ルータ, 6 DNS, 51 期限, 58/59 更新の時刻)
    for (int i = 240; i < len && b[i] != 255; ) {
        if (b[i] == 0) { i++; continue; }
        if (i + 2 > len || i + 2 + b[i+1] > len) break;
        int code = b[i], n = b[i+1];
        const uint8_t *v = b + i + 2;
        if (code == 53 && n >= 1) type = v[0];
        if (n >= 4) {
            if (code == 1) mask = be32(v);
            if (code == 3) gw = be32(v);
            if (code == 6) dns = be32(v);
            if (code == 51) lease = be32(v);
            if (code == 54) server = be32(v);
            if (code == 58) t1 = be32(v);
            if (code == 59) t2 = be32(v);
        }
        i += 2 + n;
    }
    if (type == 2 && net.dh == DH_DISCOVER && server) {             // OFFER: 要求を返す
        net.offer = be32(b + 16); net.server = server;
        net.dh = DH_REQUEST; net.retry_s = 2; net.dh_next = now + 2000;
        return dhcp_send(tx, 3);
    }
    if (type == 6 && net.dh != DH_DISCOVER && net.dh != DH_BOUND) {  // NAK: 拒否された
        dhcp_restart(now);
        return 0;
    }
    if (type == 5 && net.dh != DH_DISCOVER && net.dh != DH_BOUND) {  // ACK: 確定
        net.ip = be32(b + 16); net.mask = mask; net.gw = gw; net.dns = dns;
        if (server) net.server = server;
        memcpy(net.server_mac, rx + 6, 6);
        if (lease < 60) lease = 60;
        if (!t1 || t1 >= lease) t1 = lease / 2;
        if (!t2 || t2 >= lease || t2 < t1) t2 = lease - lease / 8;
        net.t1 = now + t1 * 1000ull; net.t2 = now + t2 * 1000ull;
        net.expire = now + lease * 1000ull;
        net.dh = DH_BOUND;
        net.acks++;
        NET_LOG("DHCP: got %s (lease %us)", ip_str(net.ip), (unsigned)lease);
    }
    return 0;
}

// 時間で進む処理: 再送、期限の管理、固定 IP への切り替え
static int dhcp_poll(uint64_t now, uint8_t *tx) {
    if (net.dh == DH_BOUND && now >= net.t1) {
        net.dh = DH_RENEW; net.xid = net_rand(); net.dh_next = now;
    }
    if (net.dh == DH_RENEW && now >= net.t2) net.dh = DH_REBIND;
    if ((net.dh == DH_RENEW || net.dh == DH_REBIND) && now >= net.expire) dhcp_restart(now);
    if (net.dh == DH_BOUND || now < net.dh_next) return 0;

    if (net.dh == DH_DISCOVER && !net.ip && now - net.start >= FALLBACK_MS) {
        net.ip = be32(FALLBACK_IP); net.mask = 0xffffff00;
        NET_LOG("DHCP: no answer, using %s", ip_str(net.ip));
    }
    if (net.dh == DH_DISCOVER) {
        net.dh_next = now + net.retry_s * 1000;
        if (net.retry_s < 16) net.retry_s *= 2;
        return dhcp_send(tx, 1);
    }
    if (net.dh == DH_REQUEST) {
        if (net.retry_s > 8) { dhcp_restart(now); return 0; }
        net.dh_next = now + net.retry_s * 1000; net.retry_s *= 2;
        return dhcp_send(tx, 3);
    }
    net.dh_next = now + 30000;                      // 更新の再送は 30 秒ごと
    return dhcp_send(tx, 3);
}

// ---------------------------------------------------------------- DNS と NTP クライアント
// NTP_SERVER の A レコードを問い合わせる。名前は「長さ + 文字」の並びで書く。
static int dns_query(uint8_t *tx) {
    uint8_t *d = tx + 42, *p = d + 12;
    net.dns_id = net_rand(); net.dns_port = 49152 + (net_rand() & 0x3fff);
    memset(d, 0, 12);
    put16(d, net.dns_id); put16(d + 2, 0x0100); put16(d + 4, 1);
    for (const char *s = NTP_SERVER; *s; ) {
        int n = 0;
        while (s[n] && s[n] != '.') n++;
        *p++ = n; memcpy(p, s, n); p += n; s += n;
        if (*s == '.') s++;
    }
    *p++ = 0; put16(p, 1); put16(p + 2, 1); p += 4;
    return udp_send(tx, net.hop_mac, net.ip, net.dns, net.dns_port, 53, p - d);
}

// 名前を読み飛ばし、次の位置を返す (0xC0 以上は圧縮された名前への参照)
static int dns_skip_name(const uint8_t *d, int len, int i) {
    while (i < len) {
        if (d[i] == 0) return i + 1;
        if ((d[i] & 0xc0) == 0xc0) return i + 2;
        i += d[i] + 1;
    }
    return len + 1;
}

// 応答から最初の A レコード (IPv4 アドレス) を取り出す。なければ 0。
static uint32_t dns_parse(const uint8_t *d, int len) {
    if (len < 12 || be16(d) != net.dns_id || !(d[2] & 0x80) || (d[3] & 15)) return 0;
    int qd = be16(d + 4), an = be16(d + 6), i = 12;
    while (qd-- > 0) i = dns_skip_name(d, len, i) + 4;
    while (an-- > 0) {
        i = dns_skip_name(d, len, i);
        if (i + 10 > len) break;
        int type = be16(d + i), n = be16(d + i + 8);
        i += 10;
        if (i + n > len) break;
        if (type == 1 && n == 4) return be32(d + i);
        i += n;
    }
    return 0;
}

// 同じ LAN なら相手へ直接、そうでなければルータへ送る
static uint32_t next_hop(uint32_t dst) {
    return ((dst ^ net.ip) & net.mask) ? net.gw : dst;
}

// NTP の要求を作る。送信時刻の欄には乱数 (cookie) を入れる。
// 正しい応答にはこの値がそのまま返ってくるので、無関係な応答を見分けられる。
static int ntp_query(uint8_t *tx, uint64_t now_us, uint64_t now_ms) {
    uint8_t *p = tx + 42;
    memset(p, 0, 48);
    p[0] = 0x23;                                    // LI=0 VN=4 mode=3
    net.cookie = net_rand();
    put32(p + 40, net.cookie); put32(p + 44, ~net.cookie);
    net.sent_us = now_us;
    net.ntp_next = now_ms + NTP_INTERVAL_S * 1000ull;
    net.hist[net.hist_pos] = now_ms + 1;
    net.hist_pos = (net.hist_pos + 1) % NTP_PER_HOUR;
    return udp_send(tx, net.hop_mac, net.ip, net.ntp_ip, 50123, 123, 48);
}

// NTP の応答から時計を合わせる。rx_us は受信した時刻 (起動からの us)。
static void ntp_parse(const uint8_t *p, int len, uint64_t rx_us) {
    if (len < 48 || (p[0] & 7) != 4 || be32(p + 24) != net.cookie ||
        be32(p + 28) != ~net.cookie) return;
    net.tm = TM_IDLE;
    if (p[1] == 0 || (p[0] >> 6) == 3) {            // 利用を控える要請、またはサーバが未同期
        net.kod_until = rx_us / 1000 + 3600000;
        NET_LOG("NTP: server refused, waiting 1 hour");
        return;
    }
    uint64_t sec = be32(p + 40);
    if (sec < 0x80000000u) sec += 1ull << 32;       // 2036 年の桁あふれ以降
    int64_t t = (int64_t)(sec - 2208988800ull) * 1000000 +
                (int64_t)(((uint64_t)be32(p + 44) * 1000000) >> 32);
    t += (int64_t)(rx_us - net.sent_us) / 2;        // 片道は往復の半分とみなす
    net.offset_us = net.synced ? t - (net.sync_unix + (int64_t)(rx_us - net.sync_local)) : 0;
    net.sync_unix = t; net.sync_local = rx_us;
    net.vs_gps_valid = gps_state(rx_us) == 1;
    if (net.vs_gps_valid) net.vs_gps_us = t - gps_unix_us(rx_us);
    net.synced = 1; net.new_sync = 1;
    NET_LOG("NTP: synced, offset %ld us", (long)net.offset_us);
}

// 直近 1 時間に送った要求の数
static int ntp_used(uint64_t now) {
    int n = 0;
    for (int i = 0; i < NTP_PER_HOUR; i++)
        if (net.hist[i] && now - (net.hist[i] - 1) < 3600000) n++;
    return n;
}

// 手動同期 ('s' キー)。上限や間隔を守れるときだけ予約する。
static void ntp_request_now(uint64_t now) {
    uint64_t prev = net.hist[(net.hist_pos + NTP_PER_HOUR - 1) % NTP_PER_HOUR];
    if (net.dh == DH_DISCOVER || net.dh == DH_REQUEST || !net.dns)
        NET_LOG("manual sync: no network yet");
    else if (net.tm != TM_IDLE)
        NET_LOG("manual sync: already in progress");
    else if (now < net.kod_until || ntp_used(now) >= NTP_PER_HOUR)
        NET_LOG("manual sync: refused (rate limit)");
    else if (prev && now - (prev - 1) < 10000)
        NET_LOG("manual sync: wait 10s between requests");
    else {
        net.ntp_next = now;
        NET_LOG("manual sync requested");
    }
}

// NTP 同期の開始とタイムアウト。続きの手順は net_handle() で進む。
static int time_poll(uint64_t now, uint64_t now_us, uint8_t *tx) {
    if (net.dh == DH_DISCOVER || net.dh == DH_REQUEST || !net.dns) return 0;
    if (net.tm != TM_IDLE) {
        if (now >= net.tm_timeout) {                // 応答なし: 後でやり直す
            // 要求を送った後なら、回数制限 (1 時間 20 回) を守れる間隔を空ける
            net.ntp_next = now + (net.tm == TM_NTP ? NTP_RETRY_S * 1000 : 16000);
            net.tm = TM_IDLE;
        }
        return 0;
    }
    if (now < net.ntp_next || now < net.kod_until || ntp_used(now) >= NTP_PER_HOUR)
        return 0;
    net.tm = TM_ARP_DNS; net.tm_timeout = now + 2000;
    net.hop = next_hop(net.dns);
    return arp_request(tx, net.hop);
}

// ---------------------------------------------------------------- 時計
// 現在使える最良の時刻を *unix_us に入れる。local は time_us_64() の値。
// 戻り値: 1 = GPS, 2 = NTP クライアント, 0 = 時刻なし
static int clock_get(uint64_t local, int64_t *unix_us) {
    if (gps_state(local)) { *unix_us = gps_unix_us(local); return 1; }
    if (net.synced) {
        *unix_us = net.sync_unix + (int64_t)(local - net.sync_local);
        return 2;
    }
    return 0;
}

// ---------------------------------------------------------------- NTP サーバ
// 応答に書く送信時刻を正確にするため、「今 + 150us」を書き込んでから符号化し、
// main.c がその時刻まで待って送り出す。符号化がこの時間内に終わる必要がある。
#define NTP_TX_DELAY_US 150

// NTP 形式 (1900 年からの秒 32 ビット + 小数 32 ビット) で書く
static void put_ntp_time(uint8_t *p, int64_t unix_us) {
    uint64_t sec = unix_us / 1000000, us = unix_us % 1000000;
    put32(p, (uint32_t)(sec + 2208988800ull));
    put32(p + 4, (uint32_t)((us << 32) / 1000000));
}

// 応答に書く root dispersion (誤差の目安, 1/65536 秒単位)。st は gps_state()
static uint32_t ntp_root_disp(int st) { return st == 1 ? 0x10 : 0x100; }

// 利用者を記録する。いっぱいなら、最も長く来ていないものを置き換える。
static void ntp_count_client(uint32_t ip, uint64_t now_us) {
    ntp_client_t *c = &net.clients[0];
    for (int i = 0; i < NTP_CLIENTS; i++) {
        ntp_client_t *k = &net.clients[i];
        if (k->ip == ip) { c = k; break; }
        if (k->last_us < c->last_us) c = k;
    }
    if (c->ip != ip) { c->ip = ip; c->count = 0; }
    c->count++;
    c->last_us = now_us;
}

// 要求 req への応答を tx + 42 に作る。送信時刻は後で ntp_stamp() が書く。
// GPS の時刻がないときは「未同期」と答える。
static int ntp_serve(const uint8_t *req, int len, uint32_t src, uint8_t *tx,
                     uint64_t rx_us) {
    if (len < 48 || (req[0] & 7) != 3) return 0;
    uint8_t *p = tx + 42;
    int vn = req[0] >> 3 & 7, state = gps_state(rx_us);
    memset(p, 0, 48);
    p[0] = (state ? 0 : 0xc0) | vn << 3 | 4;        // 状態, 版, サーバ
    p[1] = state ? 1 : 0;                           // 階層 (1 = 基準時計に直結)
    p[2] = req[2];
    p[3] = 0xEC;                                    // 精度 2^-20 秒
    put32(p + 8, ntp_root_disp(state));        // 誤差の目安
    memcpy(p + 12, "GPS", 4);
    memcpy(p + 24, req + 40, 8);                    // 要求の送信時刻を返す
    if (state) {
        put_ntp_time(p + 16, gps.ref_unix * 1000000);
        put_ntp_time(p + 32, gps_unix_us(rx_us));
    }
    net.ntp_served++;
    net.ntp_last_client = src;
    ntp_count_client(src, rx_us);
    return 1;
}

// ---------------------------------------------------------------- HTTP サーバ
// 本文の最大長。HTTP ヘッダと合わせて 1 パケット (1460 バイト) に収める。
#define WEB_MAX 1340
#define REBOOT_GUARD_US 60000000ull     // 起動からこの時間は、Web からの再起動を断る

// ページの中身を作る関数 (web.h の web_page)。main.c が登録する。
static int (*web_body)(const char *path, int len, char *buf, int size, int *json);

// 操作の要求なら種類を返す: 'r' = カウンタのリセット, 'x' = 再起動, 0 = どちらでもない。
// 他のサイトから勝手に送られるのを防ぐため、POST で、画面の JavaScript が付ける
// 独自ヘッダ X-Reset があるときだけ認める (他のサイトからは、ブラウザが独自ヘッダ
// 付きの要求を許さない)。
static int web_action(const char *p, int n) {
    static const char key[] = "\r\nx-reset:";
    if (n < 8 || memcmp(p, "POST /", 6) || !p[6] || !strchr("rxwl", p[6]) || p[7] != ' ') return 0;
    for (int i = 8, k = 0; i < n; i++) {
        char c = p[i] >= 'A' && p[i] <= 'Z' ? p[i] + 32 : p[i];
        k = c == key[k] ? k + 1 : c == key[0];
        if (!key[k]) return p[6];
    }
    return 0;
}

// TCP のチェックサム (IP アドレスなどを含めて計算する)
static uint16_t tcp_checksum(const uint8_t *ip, const uint8_t *tcp, int len) {
    uint32_t s = be16(ip + 12) + be16(ip + 14) + be16(ip + 16) + be16(ip + 18) + 6 + len;
    for (int i = 0; i + 1 < len; i += 2) s += be16(tcp + i);
    if (len & 1) s += tcp[len-1] << 8;
    while (s >> 16) s = (s & 0xffff) + (s >> 16);
    return ~s;
}

// TCP セグメントを完成させる。hlen は TCP ヘッダの長さ (オプション込み)。
// win は受け取れるデータの残り容量。オプションとデータ (len バイト) は、先に tx + 54 から書いておくこと。
static int tcp_send(uint8_t *tx, const uint8_t *dmac, uint32_t dip, uint16_t sport, uint16_t dport,
                    uint32_t seq, uint32_t ack, int flags, int win, int hlen, int len) {
    uint8_t *ip = tx + 14, *t = tx + 34;
    eth_header(tx, dmac, 0x0800);
    memset(ip, 0, 40);
    ip[0] = 0x45; put16(ip + 2, 20 + hlen + len); ip[8] = 64; ip[9] = 6;
    put32(ip + 12, net.ip); put32(ip + 16, dip);
    put16(ip + 10, ip_checksum(ip, 20));
    put16(t, sport); put16(t + 2, dport);
    put32(t + 4, seq); put32(t + 8, ack);
    t[12] = hlen / 4 << 4; t[13] = flags; put16(t + 14, win);
    put16(t + 16, tcp_checksum(ip, t, hlen + len));
    return pad60(tx, 34 + hlen + len);
}

#include "gps_tcp.h"

// カウンタを 0 に戻す。NICT への要求回数 (hist) は制限を守るために残す。
static void net_reset_counters(void) {
    net.ntp_served = net.ntp_last_client = net.web_served = 0;
    memset(net.clients, 0, sizeof net.clients);
    gps.pps_count = gps.sentences = gps.reject_total = 0;
    gt.sent = gt.dropped = gt.ignored = gt.written = 0;
}

// 接続の状態を持たない簡易 TCP。応答は、届いたセグメントの内容だけから作る。
//   SYN -> SYN+ACK,  "GET " / "POST " -> 応答全体 + FIN,  FIN -> ACK
// 1 応答は 1 セグメントに収める (大きな画面は web.h のように分割して取得させる)。
// パケットが失われたら相手の再送に任せる。
// 大きなページや双方向の通信には使えない (つなぎっぱなしの通信は gps_tcp.h を参照)。
static int tcp_input(const uint8_t *rx, const uint8_t *h, int len, uint32_t src, uint8_t *tx,
                     uint64_t now_us) {
    if (len < 20 || be16(h + 2) != 80) return 0;
    int off = (h[12] >> 4) * 4, flags = h[13], dlen = len - off;
    if (off < 20 || dlen < 0 || (flags & 0x04)) return 0;          // RST
    uint32_t seq = be32(h + 4), ack = be32(h + 8);
    uint8_t *t = tx + 34;
    int tlen = 20, plen = 0, oflags = 0x10;
    // 相手が次に期待する番号から送り、受け取った分まで確認応答する
    uint32_t oseq = ack, oack = seq + dlen + (flags & 1);
    memset(t, 0, 24);
    if (flags & 0x02) {                                             // SYN
        oflags = 0x12; oseq = seq * 2654435761u + 12345; oack = seq + 1;
        t[20] = 2; t[21] = 4; put16(t + 22, 1460); tlen = 24;
    } else if (dlen >= 5 && (!memcmp(h + off, "GET ", 4) || !memcmp(h + off, "POST ", 5))) {
        int action = web_action((const char *)h + off, dlen), refused = 0;
        // "GET " の後の "/xxx" を取り出す。中身は web.h が決める
        const char *path = (const char *)h + off + 4;
        int plen_max = dlen - 4, k = 1, json = 0, n = -1;
        while (k < plen_max && path[k] != ' ' && path[k] != '?') k++;
        static char body[WEB_MAX];
        if (action == 'r') {
            net.reset_req = 1;                                      // 実行は main.c
            n = 0;
        } else if (action == 'w' || action == 'l') {
            refused = !gt_allow(action == 'w', now_us / 1000);      // 接続がなければ断る
            n = 0;
        } else if (action == 'x') {
            // 起動直後は断る。応答が届かずブラウザが要求を再送してきたとき、
            // 再起動を繰り返してしまうのを防ぐ (NICT への要求の増えすぎも防ぐ)。
            refused = now_us < REBOOT_GUARD_US;
            if (!refused && !net.reboot_at)
                net.reboot_at = now_us + 300000;                    // 応答を送り終えてから
            n = 0;
        } else if (h[off] == 'G' && path[0] == '/' && k < plen_max && web_body)
            n = web_body(path + 1, k - 1, body, sizeof body, &json);
        int found = n >= 0;
        if (!found) n = 0;
        plen = snprintf((char *)t + 20, 1460,
                        "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
                        "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                        refused ? "503 Busy" : found ? "200 OK" : "404 Not Found",
                        json == 2 ? "text/javascript" : json ? "application/json" : "text/html", n);
        memcpy(t + 20 + plen, body, n);
        plen += n;
        oflags = 0x19;                                              // FIN PSH ACK
        if (found) net.web_served++;
    } else if (!dlen && !(flags & 1)) {
        return 0;                                                   // ACK だけなら応答不要
    }
    return tcp_send(tx, rx + 6, src, 80, be16(h), oseq, oack, oflags, 8192, tlen, plen);
}

// ---------------------------------------------------------------- main.c から呼ぶ関数
// リンクがつながった: 乱数を混ぜ直し、DHCP を最初から始める
static void net_link_up(uint64_t now_ms) {
    gt_close("link down");
    net.rnd ^= (uint32_t)now_ms * 2654435761u;
    if (!net.rnd) net.rnd = 1;
    dhcp_restart(now_ms);
}

// 定期処理。DHCP を優先し、なければ NTP を進める。
static int net_poll(uint64_t now_us, uint8_t *tx) {
    uint64_t now = now_us / 1000;
    int n = dhcp_poll(now, tx);
    if (!n) n = time_poll(now, now_us, tx);
    return n ? n : gt_poll(now, tx);
}

// NTP 応答に送信時刻を書く。フレームは net.tx_at_us ちょうどに送ること。
static void ntp_stamp(uint8_t *tx, uint64_t now_us) {
    net.tx_at_us = now_us + NTP_TX_DELAY_US;
    if (tx[43]) put_ntp_time(tx + 42 + 40, gps_unix_us(net.tx_at_us));
}

// 受信フレーム rx を処理し、応答があれば tx に作る。
// rx_us はフレームの先頭を受信した時刻。
// *type: 1 = ARP, 2 = ICMP, 3 = NTP (net.tx_at_us に送る), 4 = HTTP/TCP, 0 = その他
static int net_handle(const uint8_t *rx, int len, uint8_t *tx, int *type, uint64_t rx_us) {
    uint16_t et = be16(rx + 12);
    uint64_t now = rx_us / 1000;
    *type = 0;
    if (et == 0x0806) {
        const uint8_t *a = rx + 14;
        if (be16(a) != 1 || be16(a + 2) != 0x0800) return 0;
        if (be16(a + 6) == 1 && net.ip && be32(a + 24) == net.ip) {     // 自分への問い合わせ
            memcpy(tx, rx, 42);
            uint8_t *r = tx + 14;
            r[7] = 2;
            memcpy(r + 8, my_mac, 6); put32(r + 14, net.ip);
            memcpy(r + 18, a + 8, 10);
            eth_header(tx, a + 8, 0x0806);
            *type = 1;
            return pad60(tx, 42);
        }
        if (be16(a + 6) == 2 && be32(a + 14) == net.hop &&              // 待っていた返事
            (net.tm == TM_ARP_DNS || net.tm == TM_ARP_NTP)) {
            memcpy(net.hop_mac, a + 8, 6);
            net.tm_timeout = now + 2000;
            if (net.tm == TM_ARP_DNS) { net.tm = TM_DNS; return dns_query(tx); }
            net.tm = TM_NTP;
            return ntp_query(tx, rx_us, now);
        }
        return 0;
    }
    if (et != 0x0800) return 0;

    // ---- IPv4。長さが不正なものと、分割されたパケットは捨てる ----
    const uint8_t *ip = rx + 14;
    int ihl = (ip[0] & 15) * 4, total = be16(ip + 2);
    if ((ip[0] >> 4) != 4 || ihl < 20 || total < ihl + 8 || total > len - 14 ||
        total > 1500 || (be16(ip + 6) & 0x3fff)) return 0;
    uint32_t src = be32(ip + 12), dst = be32(ip + 16);
    const uint8_t *l4 = ip + ihl;

    if (ip[9] == 1) {                                                   // ICMP Echo (ping)
        if (memcmp(rx, my_mac, 6) || !net.ip || dst != net.ip || l4[0] != 8) return 0;
        uint16_t id = be16(l4 + 4), seq = be16(l4 + 6), skip = seq - net.ping_seq - 1;
        int same = net.ping_src == src && net.ping_id == id;
        net.ping_gap = same && skip < 1000 ? skip : 0;
        net.ping_src = src; net.ping_id = id; net.ping_seq = seq;
        int n = 14 + total;
        memcpy(tx, rx, n);
        uint8_t *o = tx + 14, *ic = o + ihl;
        eth_header(tx, rx + 6, 0x0800);
        o[8] = 64;
        put32(o + 12, net.ip); put32(o + 16, src);
        put16(o + 10, 0); put16(o + 10, ip_checksum(o, ihl));
        ic[0] = 0; put16(ic + 2, 0); put16(ic + 2, ip_checksum(ic, total - ihl));
        *type = 2;
        return pad60(tx, n);
    }
    if (ip[9] == 6) {                                                   // TCP
        if (memcmp(rx, my_mac, 6) || !net.ip || dst != net.ip) return 0;
        int n = GPS_TCP_PORT && be16(l4 + 2) == GPS_TCP_PORT
            ? gt_input(rx, l4, total - ihl, src, tx, now)
            : tcp_input(rx, l4, total - ihl, src, tx, rx_us);
        if (n) *type = 4;
        return n;
    }
    if (ip[9] == 17) {                                                  // UDP
        int ulen = be16(l4 + 4);
        if (ulen < 8 || ulen > total - ihl) return 0;
        const uint8_t *d = l4 + 8;
        int n = ulen - 8, sport = be16(l4), dport = be16(l4 + 2);
        if (sport == 67 && dport == 68) return dhcp_input(rx, d, n, now, tx);
        if (!net.ip || dst != net.ip) return 0;
        if (dport == 123) {                                             // NTP の要求
            if (!ntp_serve(d, n, src, tx, rx_us)) return 0;
            *type = 3;
            return udp_send(tx, rx + 6, net.ip, src, 123, sport, 48);
        }
        if (net.tm == TM_DNS && src == net.dns && sport == 53 && dport == net.dns_port) {
            uint32_t a = dns_parse(d, n);
            if (!a) return 0;
            net.ntp_ip = a; net.hop = next_hop(a);
            net.tm = TM_ARP_NTP; net.tm_timeout = now + 2000;
            return arp_request(tx, net.hop);
        }
        if (net.tm == TM_NTP && src == net.ntp_ip && sport == 123 && dport == 50123)
            ntp_parse(d, n, rx_us);
    }
    return 0;
}

// UNIX 時刻 [us] を日本時間の "2026-12-30 17:00:00.000" にする。
// 他の時間帯にするには、9 * 3600 の部分を変える。
static void time_str(char *s, size_t size, int64_t unix_us) {
    int64_t us = unix_us + 9 * 3600 * 1000000ll;
    uint64_t sec = us / 1000000;
    unsigned ms = us / 1000 % 1000, sod = sec % 86400;
    // 1970-01-01 からの日数を年月日に直す (3 月始まりで数え、うるう日を年末に置く)
    uint32_t z = sec / 86400 + 719468, era = z / 146097, doe = z - era * 146097;
    uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    uint32_t mp = (5 * doy + 2) / 153, day = doy - (153 * mp + 2) / 5 + 1;
    uint32_t mon = mp < 10 ? mp + 3 : mp - 9, year = yoe + era * 400 + (mon <= 2);
    snprintf(s, size, "%04u-%02u-%02u %02u:%02u:%02u.%03u", (unsigned)year, (unsigned)mon,
             (unsigned)day, sod / 3600, sod / 60 % 60, sod % 60, ms);
}
