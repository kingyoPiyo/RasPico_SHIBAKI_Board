// Web ステータス画面
//
// net.h の簡易 TCP は 1 応答 = 1 パケットなので、画面を次のように分けている。
//   /        画面の枠 (HTML + JavaScript)
//   /a - /f  各区画のデータ (JSON)。ブラウザが順番に取りに来て表に並べる
//   /r, /x   カウンタのリセット、再起動 (POST のみ。net.h の web_action)
//
// 項目を追加するには、web_data() の該当する区画に row() を 1 行足すだけでよい。
// 区画を増やすときは、web_data() に case を足し、web_html の "abcdef" にも加える。
// 1 区画は WEB_MAX バイトまで。入りきらない行は省かれる。
// 整形に時間がかかると受信の余裕が減るので、浮動小数点の書式 (%f) は使わないこと。
#pragma once
#include <stdarg.h>
#include "net.h"
#include "ui.h"

static const char web_html[] =
    "<!DOCTYPE html><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width'><title>" HOSTNAME " NTP</title><style>"
    "body{font:15px sans-serif;background:#14181d;color:#dde;margin:16px}"
    "main{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(310px,1fr))}"
    "section{background:#1f262e;padding:10px 14px;border-radius:8px}"
    "h1{font-size:20px}h2{font-size:15px;margin:0 0 6px;color:#8cf}"
    "table{width:100%;border-spacing:0}td{padding:2px 0}"
    "td+td{text-align:right}"
    "</style><h1>" HOSTNAME " NTP server <small id=s></small> <button id=z>Reset counters</button> <button id=x>Reboot</button></h1><main id=m></main><script>"
    "let E=(t,p,x)=>{let e=document.createElement(t);e.textContent=x||'';p.append(e);return e},"
    "B={};for(let k of 'abcdef')B[k]=E('section',m);"
    "let P=async(p,q)=>{if(confirm(q))try{"
    "(await fetch(p,{method:'POST',headers:{'X-Reset':1}})).ok||alert('Try later')"
    "}catch(e){alert('Failed')}};"
    "z.onclick=()=>P('/r','Reset counters?');x.onclick=()=>P('/x','Reboot?');"
    "async function go(){try{for(let k in B){"
    "let j=await(await fetch('/'+k,{signal:AbortSignal.timeout(4000)})).json(),b=B[k];"
    "b.textContent='';E('h2',b,j.t);let t=E('table',b);"
    "for(let r of j.r){let l=E('tr',t);E('td',l,r[0]);E('td',l,r[1])}}s.textContent=''"
    "}catch(e){s.textContent='(no response)'}setTimeout(go,1000)}go()</script>";

#define WEB_SATS 32             // 衛星一覧に出す数 (信号の強い順)

typedef struct { char *o; int size, n, rows; } web_t;

// 文字列を 1 つ、" で囲んで書き込む。JSON を壊す文字 (SFP の型番などに含まれうる) は
// 置き換える。
static char *web_str(char *o, const char *v) {
    *o++ = '"';
    for (; *v; v++) *o++ = *v == '"' || *v == '\\' || (uint8_t)*v < 32 ? '?' : *v;
    *o++ = '"';
    return o;
}

// 1 行 ["key","値"] を追加する。値の書式は printf と同じ。
static void row(web_t *w, const char *key, const char *fmt, ...) {
    char v[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(v, sizeof v, fmt, ap);
    va_end(ap);
    int need = strlen(key) + strlen(v) + 8;             // , [ " " , " " ]
    if (w->n + need > w->size - 4) return;              // 閉じる分を残す
    char *o = w->o + w->n;
    if (w->rows++) *o++ = ',';
    *o++ = '[';
    o = web_str(o, key);
    *o++ = ',';
    o = web_str(o, v);
    *o++ = ']';
    w->n = o - w->o;
}

// 1/scale 単位の整数を小数 digits 桁の文字列にする
static const char *web_fix(char *d, long v, long scale, int digits) {
    snprintf(d, 24, "%s%ld.%0*ld", v < 0 ? "-" : "", labs(v) / scale, digits, labs(v) % scale);
    return d;
}

// 区画 id ('a' - 'f') の JSON を作り、長さを返す。ない区画は -1。
static int web_data(char id, char *o, int size, const ui_t *u, uint64_t now) {
    web_t w = { o, size, 0, 0 };
    char d[32], e[24];
    int64_t t;
    int st = gps_state(now), src = clock_get(now, &t);
    long age = gps.ref_ns ? (long)((int64_t)(now - gps.ref_ns / 1000) / 1000000) : 0;
    static const char *const title[] = { "NTP server", "NTP clients", "Clock", "GPS",
                                         "Satellites (EL/AZ SNR)", "Network / SFP" };
    if (id < 'a' || id > 'f') return -1;
    w.n = snprintf(o, size, "{\"t\":\"%s\",\"r\":[", title[id - 'a']);
    switch (id) {
    case 'a':
        row(&w, "Status", "%s", st == 1 ? "Synchronized (GPS)" : st == 2 ? "Holdover" : "NOT synchronized");
        if (st == 2)
            row(&w, "Holdover", "%ld s, %ld s left", age, (long)(GPS_HOLDOVER_US / 1000000) - age);
        if (src) { time_str(d, sizeof d, t); d[19] = 0; }
        row(&w, "Time (JST)", "%s", src ? d : "-");
        row(&w, "Time source", "%s", src == 1 ? "GPS" : src == 2 ? "NTP client (display only)" : "none");
        row(&w, "Stratum / Leap", st ? "1 / 0" : "0 / 3 (unsynchronized)");
        row(&w, "Reference ID", "%s", st ? "GPS" : "-");
        if (st) row(&w, "Root dispersion", "%s ms", web_fix(d, ntp_root_disp(st) * 100000l / 65536, 100, 2));
        row(&w, "Address", "%s UDP 123", ip_str(net.ip));
        row(&w, "Requests", "%u (%u/min)", (unsigned)net.ntp_served, (unsigned)u->ntp_min);
        row(&w, "Uptime", "%ud %02u:%02u:%02u", (unsigned)(u->uptime_s / 86400),
            (unsigned)(u->uptime_s / 3600 % 24), (unsigned)(u->uptime_s / 60 % 60),
            (unsigned)(u->uptime_s % 60));
        row(&w, "Counting for", "%ud %02u:%02u:%02u", (unsigned)(u->count_s / 86400),
            (unsigned)(u->count_s / 3600 % 24), (unsigned)(u->count_s / 60 % 60),
            (unsigned)(u->count_s % 60));
        break;
    case 'b':
        for (int i = 0; i < NTP_CLIENTS; i++) {
            const ntp_client_t *c = &net.clients[i];
            if (c->ip) row(&w, ip_str(c->ip), "%u req, %u s ago", (unsigned)c->count,
                           (unsigned)((now - c->last_us) / 1000000));
        }
        if (!w.rows) row(&w, "-", "no requests yet");
        break;
    case 'c':
        ui_xtal(d, sizeof d);
        row(&w, "Crystal offset", "%s", gps.freq_ok ? d : "-");
        row(&w, "PPS interval", "%s us", web_fix(d, gps.interval_ns, 1000, 3));
        row(&w, "PPS residual", "%ld ns", (long)gps.resid_ns);
        row(&w, "Fit points", "%d / %d", gps.fit_n, GPS_FIT_S);
        row(&w, "PPS count", "%u", (unsigned)gps.pps_count);
        row(&w, "Last PPS", gps.pps_ns ? "%ld s ago" : "-",
            (long)((int64_t)(now - gps.pps_ns / 1000) / 1000000));
        row(&w, "PPS rejected", "%u", (unsigned)gps.reject_total);
        row(&w, "Upstream", "%s (%s)", NTP_SERVER,
            net.tm != TM_IDLE ? "syncing" : net.synced ? "ok" : "not synced");
        if (net.synced) row(&w, "Upstream sync", "%u s ago", (unsigned)((now - net.sync_local) / 1000000));
        if (net.vs_gps_valid) row(&w, "Upstream - GPS", "%s ms", web_fix(d, net.vs_gps_us, 1000, 3));
        break;
    case 'd': {
        const gps_sat_t *list[GPS_MAX_SATS];
        static const char *const q[] = { "no fix", "GPS", "DGPS", "PPS", "RTK", "RTK float",
                                         "estimated", "manual", "simulation" };
        int nmea = gps.sentences && now - gps.last_nmea < 3000000;
        row(&w, "NMEA", nmea ? "receiving" : "NOT receiving");
        row(&w, "Fix", "%s", !nmea ? "-" : gps.fix ? "valid" : "invalid");
        row(&w, "Quality", "%s", gps.quality >= 0 && gps.quality <= 8 ? q[gps.quality] : "?");
        row(&w, "Satellites", "%d used / %d in view", gps.sats, gps_sat_list(list, now));
        row(&w, "HDOP", "%s", web_fix(d, gps.hdop10, 10, 1));
        row(&w, "Sentences", "%u", (unsigned)gps.sentences);
        break;
    }
    case 'e': {
        const gps_sat_t *list[GPS_MAX_SATS];
        int n = gps_sat_list(list, now);
        for (int i = 0; i < n && i < WEB_SATS; i++) {
            snprintf(d, sizeof d, "%s %u", ui_sys(list[i]->sys), list[i]->prn);
            row(&w, d, "%u/%u %u", list[i]->el, list[i]->az, list[i]->snr);
        }
        if (!n) row(&w, "-", "none");
        if (n > WEB_SATS) row(&w, "others", "%d", n - WEB_SATS);
        break;
    }
    case 'f': {
        const sfp_t *m = &u->sfp;
        row(&w, "Link / DHCP", "%s / %s", u->link ? "up" : "down",
            net.dh >= DH_BOUND ? "bound" : net.ip ? "fallback address" : "requesting");
        row(&w, "Gateway", "%s", ip_str(net.gw));
        row(&w, "DNS", "%s", ip_str(net.dns));
        row(&w, "MAC", "%02x:%02x:%02x:%02x:%02x:%02x", my_mac[0], my_mac[1], my_mac[2],
            my_mac[3], my_mac[4], my_mac[5]);
        row(&w, "RX", "%u kbps, %u fps", (unsigned)u->rx_kbps, (unsigned)u->rx_pps);
        row(&w, "TX", "%u kbps, %u fps", (unsigned)u->tx_kbps, (unsigned)u->tx_pps);
        row(&w, "Frames ok / FCS error", "%u / %u", (unsigned)u->ok, (unsigned)u->ng);
        row(&w, "Skipped / late / miss", "%u / %u / %u", (unsigned)u->drop,
            (unsigned)u->lost, (unsigned)u->miss);
        row(&w, "Worst RX delay", "%u us (buffer %u)", (unsigned)u->lag_max,
            (unsigned)u->rx_buf_us);
        row(&w, "Ping replies / lost", "%u / %u", (unsigned)u->icmp, (unsigned)u->gaps);
        if (!m->present) { row(&w, "SFP", "no response"); break; }
        row(&w, "SFP", "%s %s", m->vendor, m->pn);
        row(&w, "SFP serial", "%s", m->sn);
        if (!m->ddm) { row(&w, "SFP monitor", "not supported"); break; }
        row(&w, "SFP temp / Vcc", "%s C / %s V", web_fix(d, lrintf(m->temp * 10), 10, 1),
            web_fix(e, lrintf(m->vcc * 100), 100, 2));
        row(&w, "SFP TX / RX", "%s / %s dBm", web_fix(d, ui_dbm10(m->tx_mw), 10, 1),
            web_fix(e, ui_dbm10(m->rx_mw), 10, 1));
        break;
    }
    }
    w.n += snprintf(o + w.n, size - w.n, "]}");
    return w.n;
}

// net.h から呼ばれる。path は "/" の後の文字列 (len 文字)。
// 本文を o に書いて長さを返す。ないページは -1。*json は内容の種類。
static int web_page(const char *path, int len, char *o, int size, int *json) {
    *json = len == 1;
    if (len == 1) return web_data(path[0], o, size, &ui, time_us_64());
    if (len) return -1;
    memcpy(o, web_html, sizeof web_html - 1);
    return sizeof web_html - 1;
}
_Static_assert(sizeof web_html <= WEB_MAX, "web_html が 1 パケットに収まらない");
