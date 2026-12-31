// 1PPS の精密な時刻測定 (PIO)
//
// PIO のカウンタ (netmon.pio の pps_count) が、1PPS の立ち上がりを 5.33ns 単位で記録する。
// カウンタと time_us_64() は同じ水晶から作られているので、起動時に一度だけ
// 開始時刻を合わせれば、その後はずれない。結果は「起動からの ns」で得られる。
//
// 使い方: pps_start() を 1 回、その後 pps_read() をときどき呼ぶ。
// カウンタは約 23 秒で一周するため、エッジから 10 秒以内に読み出すこと。
#pragma once
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/timer.h"
#include "hardware/sync.h"
#include "netmon.pio.h"
#include "gps.h"

#define PPS_PIO pio1
#define PPS_SM  0

static uint64_t pps_start_us;               // カウンタを動かし始めた時刻

static void pps_start(uint pin) {
    uint off = pio_add_program(PPS_PIO, &pps_count_program);
    pio_sm_config c = pps_count_program_get_default_config(off);
    sm_config_set_jmp_pin(&c, pin);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    // 起動時に High だった場合を立ち上がりと誤認しないよう、立ち下がり待ちから始める
    pio_sm_init(PPS_PIO, PPS_SM, off + pps_count_offset_high, &c);
    pio_sm_exec(PPS_PIO, PPS_SM, pio_encode_mov_not(pio_x, pio_null));  // X = 全ビット 1

    // us の変わり目に合わせて開始する (誤差は 0.1us 程度で、以後は一定)
    uint32_t save = save_and_disable_interrupts();
    uint64_t t = time_us_64() + 2;
    while (timer_hw->timerawl != (uint32_t)t) {}
    pio_sm_set_enabled(PPS_PIO, PPS_SM, true);
    restore_interrupts(save);
    pps_start_us = t;
}

// 新しい 1PPS があれば、立ち上がりの時刻 [ns] を *ns に入れて true を返す
static bool pps_read(int64_t *ns) {
    if (pio_sm_is_rx_fifo_empty(PPS_PIO, PPS_SM)) return false;
    uint32_t x = pio_sm_get(PPS_PIO, PPS_SM);
    *ns = pps_count_to_ns(x, pps_start_us, time_us_64());
    return true;
}
