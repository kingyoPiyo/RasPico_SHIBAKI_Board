// ネットワーク処理と画面表示の PC 上テスト (net.h, gps.h, sfp.h, ui.h)
//  サーバの応答を模擬したフレームを net_handle() に渡し、返答を確認する。
//  問題があれば assert で止まり、すべて通れば最後に "net ok" と表示する。
// 実行: gcc -I.. test_net.c -lm -o test_net && ./test_net
#define NET_LOG(...) ((void)0)
#include <assert.h>
#include <stdio.h>
#include "codec.h"
#include "ui.h"
static ui_t ui;
static uint64_t time_us_64(void) { return 3000000; }
#include "web.h"
static uint8_t tx[1600], rx[1600], tx2[1600];
static const uint8_t smac[6] = {0xaa,1,2,3,4,5};
#define SRV 0xC0A82501u
#define ME  0xC0A825D2u
#define NTPIP 0x85F3EEA3u
static int udp_from(uint32_t s, uint32_t d, int sp, int dp, const uint8_t *pl, int n) {
    memcpy(rx + 42, pl, n);
    int l = udp_send(rx, my_mac, s, d, sp, dp, n);
    memcpy(rx + 6, smac, 6);
    return l;
}
static int dhcp_reply(int type) {
    uint8_t b[300] = {2,1,6};
    put32(b+4, net.xid); put32(b+16, ME); memcpy(b+28, my_mac, 6); put32(b+236, 0x63825363);
    uint8_t *o = b+240;
    *o++=53;*o++=1;*o++=type;
    int codes[] = {1,3,6,54,51}; uint32_t v[] = {0xffffff00,SRV,SRV,SRV,600};
    for (int i=0;i<5;i++){*o++=codes[i];*o++=4;put32(o,v[i]);o+=4;}
    *o=255;
    return udp_from(SRV, 0xffffffff, 67, 68, b, 300);
}
static int arp_reply(uint32_t who) {
    memset(rx, 0, 60); memcpy(rx, my_mac, 6); memcpy(rx+6, smac, 6); put16(rx+12, 0x0806);
    uint8_t *a = rx+14; put16(a,1); put16(a+2,0x800); a[4]=6; a[5]=4; put16(a+6,2);
    memcpy(a+8, smac, 6); put32(a+14, who); memcpy(a+18, my_mac, 6); put32(a+24, net.ip);
    return 60;
}
int main(void) {
    codec_init(); int type, n;
    net_link_up(1000);
    n = net_poll(1000000, tx); assert(n == 342 && be32(tx+30) == 0xffffffff && tx[42+242] == 1);
    n = dhcp_reply(2); n = net_handle(rx, n, tx, &type, 1100000); assert(n == 342 && tx[42+242] == 3);
    n = dhcp_reply(5); assert(net_handle(rx, n, tx, &type, 1200000) == 0);
    assert(net.dh == DH_BOUND && net.ip == ME && net.dns == SRV);
    n = net_poll(1300000, tx); assert(n == 60 && be16(tx+12) == 0x806 && be32(tx+38) == SRV);
    n = arp_reply(SRV); n = net_handle(rx, n, tx, &type, 1400000);
    assert(n && be16(tx+36) == 53 && net.tm == TM_DNS);
    // DNS の応答: 質問 + 圧縮した名前の A レコード 1 件
    uint8_t d[200]; int q = n - 42; memcpy(d, tx+42, 29); (void)q;
    d[2] = 0x81; d[3] = 0x80; put16(d+6, 1);
    int i = 29; put16(d+i,0xc00c); put16(d+i+2,1); put16(d+i+4,1); put32(d+i+6,60); put16(d+i+10,4); put32(d+i+12,NTPIP);
    n = udp_from(SRV, ME, 53, net.dns_port, d, i+16);
    n = net_handle(rx, n, tx, &type, 1500000); assert(n == 60 && net.ntp_ip == NTPIP && be32(tx+38) == SRV);
    n = arp_reply(SRV); n = net_handle(rx, n, tx, &type, 2000000);
    assert(n == 90 && be32(tx+30) == NTPIP && be16(tx+36) == 123);
    uint8_t p[48] = {0x24, 1};
    memcpy(p+24, tx+42+40, 8);
    put32(p+40, 2208988800u + 1798619696u); put32(p+44, 0x80000000u);   // .5 s
    n = udp_from(NTPIP, ME, 123, 50123, p, 48);
    net_handle(rx, n, tx, &type, 2010000);
    assert(net.synced);
    char s[32]; time_str(s, sizeof s, 2010000); printf("%s\n", s);
    assert(net_poll(3000000, tx) == 0);                         // 周期が来るまで送らない
    assert(net_poll(2000000 + 256000000ull, tx) == 60);         // 次の周期
    // 応答がなければ 180 秒後に再試行する (次の周期までは待たない)
    net.tm = TM_NTP; net.tm_timeout = 2000000; net.ntp_next = 9000000;
    assert(!time_poll(2000000, 0, tx) && net.tm == TM_IDLE && net.ntp_next == 2000000 + 180000);
    // ARP + ping
    memset(rx, 0, 100); eth_header(rx, BCAST, 0x806); memcpy(rx+6, smac, 6);
    uint8_t *a = rx+14; put16(a,1); put16(a+2,0x800); a[4]=6; a[5]=4; put16(a+6,1);
    memcpy(a+8,smac,6); put32(a+14,SRV); put32(a+24,ME);
    assert(net_handle(rx, 60, tx, &type, 3000000) == 60 && type == 1);
    for (int size = 0; size <= 1472; size += 7) {
        uint8_t pl[1600] = {8,0}; for (int j=0;j<size;j++) pl[8+j]=j;
        memcpy(rx+34, pl, 8+size);
        uint8_t *ip = rx+14; memset(ip,0,20); ip[0]=0x45; put16(ip+2,28+size); ip[9]=1; put32(ip+12,SRV); put32(ip+16,ME);
        eth_header(rx, my_mac, 0x800); memcpy(rx+6, smac, 6);
        int len = 42+size < 60 ? 60 : 42+size;
        n = net_handle(rx, len, tx2, &type, 4000000);
        assert(n == len && type == 2 && !ip_checksum(tx2+14,20) && !ip_checksum(tx2+34,8+size));
    }
    // DHCP サーバなしでの固定 IP と、期限前の更新
    net_link_up(0); for (uint64_t t = 0; t < 70000; t += 100) net_poll(t*1000, tx);
    assert(net.ip == ME && net.dh == DH_DISCOVER);
    net_link_up(0); net_poll(0, tx); n = dhcp_reply(2); net_handle(rx,n,tx,&type,0); n = dhcp_reply(5); net_handle(rx,n,tx,&type,0);
    n = net_poll(300000000ull, tx); assert(n && net.dh == DH_RENEW && be32(tx+30) == SRV);
    n = dhcp_reply(5); net_handle(rx,n,tx,&type,300100000ull); assert(net.dh == DH_BOUND);
    // 手動同期と 1 時間あたりの上限
    net_link_up(10000000); net_poll(10000000000ull, tx); n = dhcp_reply(2); net_handle(rx,n,tx,&type,10000000000ull); n = dhcp_reply(5); net_handle(rx,n,tx,&type,10000000000ull);
    int sent = 0;
    for (uint64_t ms = 10000000; ms < 10000000 + 1800000; ms += 11000) {
        ntp_request_now(ms);
        if (time_poll(ms, ms * 1000, tx)) {      // 途中の手順は完了したことにする
            net.hop_mac[0] = 0; ntp_query(tx, ms * 1000, ms); sent++; net.tm = TM_IDLE;
        }
    }
    assert(sent == 20);
    static ui_t u; u.link = 1; u.crc_dma = 1; u.rx_kbps = 6570; u.rx_pps = 538; u.rx_peak = 6600;
    for (int i = 0; i < HIST_LEN; i++) u.rx_hist[i] = i * 100, u.tx_hist[i] = (i % 8) * 50;
    uint8_t a0[96] = {0}, a2[128] = {0};
    memcpy(a0+20, "EXAMPLE         ", 16); memcpy(a0+40, "SFP-100FX       ", 16); memcpy(a0+56,"1.0 ",4);
    memcpy(a0+68, "ABC123456       ", 16); memcpy(a0+84, "250101  ", 8); a0[60]=5; a0[61]=30; a0[12]=1; a0[92]=0x68;
    for (int i=0;i<63;i++) a0[63]+=a0[i];
    a2[96]=35; a2[97]=128; put16(a2+98,32900); put16(a2+100,7500); put16(a2+102,316); put16(a2+104,100);
    sfp_parse_id(&u.sfp, a0); sfp_parse_diag(&u.sfp, a2);
    assert(u.sfp.cksum_ok && u.sfp.ddm);
    char line[192];
    for (int r = 0; (n = ui_line(r, line, sizeof line, &u, 11800000000ull)); r++) {
        assert(n < (int)sizeof line); fputs(line, stdout);
    }
    // GPS の時計
    char l1[] = "$GPRMC,083456.00,A,3541.0000,N,13945.0000,E,0.0,0.0,311226,,,A*00";
    { uint8_t sum = 0; char *p = l1 + 1; while (*p != '*') sum ^= *p++; sprintf(p + 1, "%02X", sum); }
    gps_pps(1000000000); gps_pps(2000005000); assert(gps_sentence(l1, 2100000) && gps_state(2100000) == 1);
    char s2[32]; time_str(s2, sizeof s2, gps_unix_us(2000005)); puts(s2);
    assert(!strncmp(s2, "2026-12-31 17:34:56.000", 23));
    // NTP サーバ
    net.ip = ME;
    uint8_t rq[48] = {0x23}; put32(rq + 40, 0x11223344);
    n = udp_from(SRV, ME, 40000, 123, rq, 48);
    n = net_handle(rx, n, tx, &type, 2500000);
    assert(type == 3 && n == 90 && tx[42] == 0x24 && tx[43] == 1 && be32(tx + 66) == 0x11223344);
    ntp_stamp(tx, 2500100); assert(be32(tx + 82) == be32(tx + 74) && net.tx_at_us == 2500250);
    // Web の各区画: 長さと、最長の応答が 1 パケットに収まること
    web_body = web_page;
    for (int i = 0; i < 48; i++) gps_sat_update("PLAB"[i % 4], i + 100, 80, 300, 40, 2900000);
    ui.sfp.present = ui.sfp.ddm = 1;
    memset(ui.sfp.vendor, '"', 16); memset(ui.sfp.pn, 'W', 16); memset(ui.sfp.sn, 'W', 16);
    for (const char *p = " abcdefgh"; *p; p++) {
        char o[WEB_MAX]; int json, len = web_page(p, *p != ' ', o, sizeof o, &json);
        assert(*p == 'h' ? len < 0 : len > 0 && len <= WEB_MAX);
        if (len > 0 && json) assert(!memcmp(o + len - 3, "]]}", 3));
    }
    memset(gps.sat, 0, sizeof gps.sat);
    // HTTP
    static const char *req = "GET / HTTP/1.1\r\nHost: x\r\n\r\n";
    for (int step = 0; step < 3; step++) {
        uint8_t seg[200] = {0}; int dl = step == 1 ? strlen(req) : 0;
        put16(seg, 50000); put16(seg + 2, 80); put32(seg + 4, 100); put32(seg + 8, 200);
        seg[12] = 0x50; seg[13] = step == 0 ? 2 : step == 1 ? 0x18 : 0x11;
        memcpy(seg + 20, req, dl);
        eth_header(rx, my_mac, 0x800); memcpy(rx + 6, smac, 6);
        uint8_t *ip = rx + 14; memset(ip, 0, 20); ip[0] = 0x45; put16(ip + 2, 40 + dl); ip[9] = 6;
        put32(ip + 12, SRV); put32(ip + 16, ME); memcpy(rx + 34, seg, 20 + dl);
        n = net_handle(rx, dl ? 54 + dl : 60, tx, &type, 3000000);
        assert(type == 4 && n >= 60 && !ip_checksum(tx + 14, 20));
        int tl = be16(tx + 16) - 20;
        assert(tcp_checksum(tx + 14, tx + 34, tl) == 0);
        if (step == 1) assert(!memcmp(tx + 54, "HTTP/1.1 200 OK", 15) && n <= 1514);
        assert(tx[47] == (step == 0 ? 0x12 : step == 1 ? 0x19 : 0x10));
    }
    // 衛星情報と GPS ページ
    for (int msg = 0; msg < 10; msg++) {
        char l[120]; int len = sprintf(l, "$%sGSV,3,1,12", msg < 5 ? "GP" : "GL");
        for (int k = 0; k < 4; k++) len += sprintf(l + len, ",%02d,45,123,%02d", msg * 4 + k + 1, 20 + msg + k);
        uint8_t sum = 0; for (char *p = l + 1; *p; p++) sum ^= *p; sprintf(l + len, "*%02X", sum);
        assert(gps_sentence(l, 2600000));
    }
    const gps_sat_t *sl[GPS_MAX_SATS]; assert(gps_sat_list(sl, 2600000) == 40 && sl[0]->snr >= sl[39]->snr);
    for (int r = 0; (n = ui_gps_line(r, line, sizeof line, 2600000)); r++) { assert(n < (int)sizeof line); fputs(line, stdout); }
    // カウンタのリセット: 独自ヘッダ付きの POST だけを受け付け、NICT の回数制限は残す
    static const struct { const char *req; int reset, code; } posts[] = {
        { "POST /r HTTP/1.1\r\nHost: x\r\nX-Reset: 1\r\n\r\n", 1, 200 },
        { "POST /r HTTP/1.1\r\nhost: x\r\nx-reset: 1\r\n\r\n", 1, 200 },
        { "POST /r HTTP/1.1\r\nHost: x\r\n\r\n", 0, 404 },
        { "GET /r HTTP/1.1\r\nX-Reset: 1\r\n\r\n", 0, 404 },
        { "POST /a HTTP/1.1\r\nX-Reset: 1\r\n\r\n", 0, 404 },
        { "GET /x HTTP/1.1\r\nX-Reset: 1\r\n\r\n", 0, 404 },
        { "GET /a HTTP/1.1\r\n\r\n", 0, 200 },
    };
    for (int i = 0; i < 7; i++) {
        int dl = strlen(posts[i].req);
        uint8_t *ip = rx + 14, *t = rx + 34;
        eth_header(rx, my_mac, 0x800); memcpy(rx + 6, smac, 6);
        memset(ip, 0, 40); ip[0] = 0x45; put16(ip + 2, 40 + dl); ip[9] = 6;
        put32(ip + 12, SRV); put32(ip + 16, ME);
        put16(t, 50001); put16(t + 2, 80); t[12] = 0x50; t[13] = 0x18;
        memcpy(t + 20, posts[i].req, dl);
        net.reset_req = 0;
        assert(net_handle(rx, 54 + dl, tx, &type, 3000000) && type == 4);
        assert(net.reset_req == posts[i].reset && atoi((char *)tx + 54 + 9) == posts[i].code);
    }
    // 再起動: 起動直後は断り、その後は 1 回だけ予約する
    static const char *rb = "POST /x HTTP/1.1\r\nHost: x\r\nX-Reset: 1\r\n\r\n";
    for (int i = 0; i < 3; i++) {
        uint64_t t_us = i == 0 ? 59000000 : 61000000 + i * 100000;
        int dl = strlen(rb);
        put16(rx + 16, 40 + dl); memcpy(rx + 54, rb, dl);
        net.reset_req = 0;
        assert(net_handle(rx, 54 + dl, tx, &type, t_us) && !net.reset_req);
        assert(atoi((char *)tx + 63) == (i ? 200 : 503) && net.reboot_at == (i ? 61400000 : 0));
    }
    net.ntp_served = 5; net.hist[3] = 123;
    net_reset_counters();
    assert(!net.ntp_served && !net.clients[0].ip && net.hist[3] == 123);
    // ping の連番の抜け (16 ビットの一周を含む)。別の ping が始まったときは数えない
    static const struct { uint16_t id, seq; uint32_t gap; } pg[] = {
        { 7, 65533, 0 }, { 7, 65534, 0 }, { 7, 1, 2 }, { 7, 2, 0 }, { 8, 9, 0 }, { 8, 10, 0 }, { 8, 10, 0 } };
    for (int i = 0; i < 7; i++) {
        uint8_t *ip = rx + 14;
        eth_header(rx, my_mac, 0x800); memset(ip, 0, 60);
        ip[0] = 0x45; put16(ip + 2, 46); ip[9] = 1; put32(ip + 12, SRV); put32(ip + 16, ME);
        rx[34] = 8; put16(rx + 38, pg[i].id); put16(rx + 40, pg[i].seq);
        assert(net_handle(rx, 60, tx, &type, 5000000) && type == 2 && net.ping_gap == pg[i].gap);
    }
    puts("\nnet ok");
}
