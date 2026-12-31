// SFP0 の I2C 読み出し (コア1)
//
// 1 回の読み出しに数十 ms かかるため、受信を止めないようコア1 で動かす。
// 結果は sfp_shared に入れ、コア0 は sfp_get() でコピーを受け取る。
// 配線がハードウェア I2C のピンと合わない基板もあるので、GPIO を直接操作している。
//
// コア1 に他の処理を追加するときは sfp_core1() のループに入れる。
// コア間で共有する値は、sfp_lock のように排他制御をすること。
#pragma once
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/sync.h"
#include "sfp.h"

// 初期値はジャンパ改修済みの基板用 (doc/Rev1.0_Jumper.png)。
// 応答がなければ SCL と SDA を入れ替えて試すので、未改修の基板にも対応する。
static uint sfp_scl = 13, sfp_sda = 12;
static sfp_t sfp_shared;
static spin_lock_t *sfp_lock;

// オープンドレイン動作: 0 は Low 出力、1 は入力にして基板のプルアップに任せる
static void line(uint pin, int high) { gpio_set_dir(pin, !high); sleep_us(5); }

// SCL を上げる。相手が Low に保っている間 (クロックストレッチ) は待つ。
static void scl_high(void) {
    gpio_set_dir(sfp_scl, false);
    for (int i = 0; i < 200 && !gpio_get(sfp_scl); i++) sleep_us(5);   // 最大 1ms
    sleep_us(5);
}

// 開始条件と停止条件
static void i2c_start_(void) { line(sfp_sda, 1); scl_high(); line(sfp_sda, 0); line(sfp_scl, 0); }
static void i2c_stop_(void)  { line(sfp_sda, 0); scl_high(); line(sfp_sda, 1); }

// 1 バイト送る
static int i2c_out(uint8_t b) {                 // ACK があれば 1
    for (int i = 7; i >= 0; i--) { line(sfp_sda, b >> i & 1); scl_high(); line(sfp_scl, 0); }
    line(sfp_sda, 1); scl_high();
    int ack = !gpio_get(sfp_sda);
    line(sfp_scl, 0);
    return ack;
}

// 1 バイト受け取る。最後のバイトだけ ack = 0 にする。
static uint8_t i2c_in(int ack) {
    uint8_t b = 0;
    line(sfp_sda, 1);
    for (int i = 0; i < 8; i++) { scl_high(); b = b << 1 | gpio_get(sfp_sda); line(sfp_scl, 0); }
    line(sfp_sda, !ack); scl_high(); line(sfp_scl, 0);
    line(sfp_sda, 1);
    return b;
}

// デバイス dev の reg 番地から n バイト読む。成功すれば 1。
static int sfp_read(uint8_t dev, uint8_t reg, uint8_t *d, int n) {
    i2c_start_();
    int ok = i2c_out(dev << 1) && i2c_out(reg);
    if (ok) { i2c_start_(); ok = i2c_out(dev << 1 | 1); }
    if (ok) for (int i = 0; i < n; i++) d[i] = i2c_in(i < n - 1);
    i2c_stop_();
    return ok;
}

// コア1 の本体。約 1 秒ごとに読み直すので、モジュールの抜き差しにも追従する。
static void sfp_core1(void) {
    static uint8_t a0[96], a2[128];
    for (uint p = 12; p <= 13; p++) { gpio_init(p); gpio_put(p, 0); }
    while (true) {
        sfp_t s = {0};
        if (sfp_read(0x50, 0, a0, sizeof a0)) {
            sfp_parse_id(&s, a0);
            if (s.ddm && !s.addr_change && sfp_read(0x51, 0, a2, sizeof a2))
                sfp_parse_diag(&s, a2);
            else
                s.ddm = 0;
        } else {                                // 応答なし: 次はピンを入れ替えて試す
            uint t = sfp_scl; sfp_scl = sfp_sda; sfp_sda = t;
        }
        uint32_t irq = spin_lock_blocking(sfp_lock);
        sfp_shared = s;
        spin_unlock(sfp_lock, irq);
        sleep_ms(1000);
    }
}

// コア1 を起動する (コア0 から 1 回だけ呼ぶ)
static void sfp_start(void) {
    sfp_lock = spin_lock_init(spin_lock_claim_unused(true));
    multicore_launch_core1(sfp_core1);
}

// 最新の情報をコピーして受け取る (コア0 用)
static void sfp_get(sfp_t *s) {
    uint32_t irq = spin_lock_blocking(sfp_lock);
    *s = sfp_shared;
    spin_unlock(sfp_lock, irq);
}
