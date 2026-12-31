// NRZI / 4B5B の高速復号 (Cortex-M0+ 用, J/K を見つけた後の本体部分)
//
// int fx_decode(fx_ctx_t *c, const uint32_t *words, int nwords);
//   戻り値: 1 = フレームの終わり, 0 = 続きのデータが必要
//   c は rx.h の fx_ctx_t。メンバをオフセットで直接参照しているので、並びを変えないこと。
//
// codec.h の rx_feed() と同じ処理を、変数をすべてレジスタに置いて行う。
// 1 ワード (32 サンプル) を 8 サンプルずつ 4 回に分け、同じコードを 4 つ並べている。
//   backN 側 : 表を引いてビットを追加する (毎回通る)
//   emitN 側 : 10 ビットたまったら 1 バイト書き出す (たまに通る)
// 直すときは 4 つとも同じように変更すること。
//
// レジスタの割り当て
//   r0  復号したビット列 (acc)      r1  そのうち未処理のビット数 (nbits)
//   r2  現在の状態の表の位置         r3  変化した位置 (32 サンプル分)
//   r4, r5  作業用                   r6  dec10 の先頭      r7  書き込み先
//   r8  nrzi_lut の先頭              r9  0x3C00 (次の状態を取り出すマスク)
//   r10 直前のサンプル               r11 読み込み位置      r12 読み込みの終わり
//   lr  書き込み先の上限
.syntax unified
.cpu cortex-m0plus
.thumb
.section .time_critical.fx_decode, "ax"
.global fx_decode
.type fx_decode, %function
.thumb_func

fx_decode:
    // ---- レジスタを退避し、fx_ctx_t から状態を読み込む ----
    push    {r4-r7, lr}
    mov     r4, r8
    mov     r5, r9
    mov     r6, r10
    mov     r7, r11
    push    {r4-r7}
    push    {r0}                // ctx
    lsls    r2, r2, #2
    adds    r2, r1, r2
    mov     r11, r1             // src
    mov     r12, r2             // src end
    ldr     r3, [r0, #8]        // lut base
    mov     r8, r3
    ldr     r2, [r0, #12]       // state offset
    add     r2, r8
    ldr     r3, [r0, #16]       // previous sample
    mov     r10, r3
    ldr     r7, [r0, #20]       // dst
    ldr     r3, [r0, #24]       // dst limit
    mov     lr, r3
    ldr     r6, [r0, #28]       // dec10
    movs    r3, #15
    lsls    r3, r3, #10
    mov     r9, r3
    ldr     r1, [r0, #4]        // nbits
    ldr     r0, [r0, #0]        // acc

// ---- 1 ワード (32 サンプル) ごとの処理 ----
word_loop:
    mov     r4, r11
    cmp     r4, r12
    bhs     done_more
    cmp     r7, lr
    bhs     done_end            // 長すぎる: 終わりとして扱う
    ldmia   r4!, {r3}
    mov     r11, r4
    lsls    r4, r3, #1          // 変化した位置 = w ^ ((w << 1) | 直前)
    mov     r5, r10
    orrs    r4, r5
    lsrs    r5, r3, #31
    mov     r10, r5
    eors    r3, r4
    // 8 サンプル分 (1 回目)。以降の back0 - back2 も同じ内容
    uxtb    r4, r3              // 下位 8 サンプル分の変化位置
    lsls    r4, r4, #2
    ldr     r4, [r2, r4]        // 表: ビット列<<16 | 次の状態<<10 | ビット数
    lsls    r0, r4              // acc <<= ビット数 (シフト量は下位 8 ビットが使われる)
    lsrs    r5, r4, #16
    orrs    r0, r5              // acc |= 得られたビット列
    uxtb    r5, r4
    adds    r1, r5              // nbits += ビット数
    mov     r2, r9
    ands    r2, r4
    add     r2, r8              // 次の状態の表へ移る
    lsrs    r3, r3, #8          // 次の 8 サンプルへ
    cmp     r1, #10
    bhs     emit0               // 10 ビット以上たまった
back0:
    uxtb    r4, r3
    lsls    r4, r4, #2
    ldr     r4, [r2, r4]        // ビット列<<16 | 次の状態<<10 | ビット数
    lsls    r0, r4              // シフト量は下位 8 ビット
    lsrs    r5, r4, #16
    orrs    r0, r5
    uxtb    r5, r4
    adds    r1, r5
    mov     r2, r9
    ands    r2, r4
    add     r2, r8
    lsrs    r3, r3, #8
    cmp     r1, #10
    bhs     emit1
back1:
    uxtb    r4, r3
    lsls    r4, r4, #2
    ldr     r4, [r2, r4]        // ビット列<<16 | 次の状態<<10 | ビット数
    lsls    r0, r4              // シフト量は下位 8 ビット
    lsrs    r5, r4, #16
    orrs    r0, r5
    uxtb    r5, r4
    adds    r1, r5
    mov     r2, r9
    ands    r2, r4
    add     r2, r8
    lsrs    r3, r3, #8
    cmp     r1, #10
    bhs     emit2
back2:
    uxtb    r4, r3
    lsls    r4, r4, #2
    ldr     r4, [r2, r4]        // ビット列<<16 | 次の状態<<10 | ビット数
    lsls    r0, r4              // シフト量は下位 8 ビット
    lsrs    r5, r4, #16
    orrs    r0, r5
    uxtb    r5, r4
    adds    r1, r5
    mov     r2, r9
    ands    r2, r4
    add     r2, r8
    cmp     r1, #10
    bhs     emit3
back3:
    b       word_loop

// ---- 1 バイト書き出す。emit1 - emit3 も同じ内容 ----
emit0:
    subs    r1, #10
    movs    r4, r0
    lsrs    r4, r1              // 古い方の 10 ビットを下に寄せる
    lsls    r4, r4, #22
    lsrs    r4, r4, #21         // 10 ビットだけ残して 2 倍 (int16_t の表の位置)
    ldrsh   r4, [r6, r4]        // dec10[符号]
    cmp     r4, #0
    blt     done_end            // 不正な符号 = T/R など = フレームの終わり
    strb    r4, [r7]
    adds    r7, #1
    cmp     r1, #10
    bhs     emit0               // まだ 10 ビット以上あれば続ける
    b       back0
emit1:
    subs    r1, #10
    movs    r4, r0
    lsrs    r4, r1
    lsls    r4, r4, #22
    lsrs    r4, r4, #21
    ldrsh   r4, [r6, r4]
    cmp     r4, #0
    blt     done_end
    strb    r4, [r7]
    adds    r7, #1
    cmp     r1, #10
    bhs     emit1
    b       back1
emit2:
    subs    r1, #10
    movs    r4, r0
    lsrs    r4, r1
    lsls    r4, r4, #22
    lsrs    r4, r4, #21
    ldrsh   r4, [r6, r4]
    cmp     r4, #0
    blt     done_end
    strb    r4, [r7]
    adds    r7, #1
    cmp     r1, #10
    bhs     emit2
    b       back2
emit3:
    subs    r1, #10
    movs    r4, r0
    lsrs    r4, r1
    lsls    r4, r4, #22
    lsrs    r4, r4, #21
    ldrsh   r4, [r6, r4]
    cmp     r4, #0
    blt     done_end
    strb    r4, [r7]
    adds    r7, #1
    cmp     r1, #10
    bhs     emit3
    b       back3

// ---- 状態を fx_ctx_t に書き戻して戻る ----
done_end:
    movs    r5, #1
    b       save
done_more:
    movs    r5, #0
save:
    pop     {r4}                // ctx
    str     r0, [r4, #0]
    str     r1, [r4, #4]
    mov     r3, r8
    subs    r2, r2, r3
    str     r2, [r4, #12]
    mov     r3, r10
    str     r3, [r4, #16]
    str     r7, [r4, #20]
    movs    r0, r5
    pop     {r4-r7}
    mov     r8, r4
    mov     r9, r5
    mov     r10, r6
    mov     r11, r7
    pop     {r4-r7, pc}
.size fx_decode, . - fx_decode
