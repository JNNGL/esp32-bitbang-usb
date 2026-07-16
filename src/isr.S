#include "xtensa_context.h"
#include "xtensa/config/xt_specreg.h"
#include "soc/gpio_reg.h"

.section .data
_l5_stack: .space 32

.section .iram1,"ax"
.global xt_highint5
.type xt_highint5,@function

.align 4

.literal_position
recv_buf_ptr: .word recv_buf
recv_idx_ptr: .word recv_idx
pckt_buf_ptr: .word pckt_buf
pckt_idx_ptr: .word pckt_idx

.align 4

xt_highint5:
    movi a0, _l5_stack
    s32i a2, a0, 0
    s32i a3, a0, 4
    s32i a4, a0, 8
    s32i a5, a0, 12
    s32i a6, a0, 16
    s32i a7, a0, 20
    s32i a8, a0, 24

    movi a2, GPIO_STATUS_REG
    l32i a3, a2, 0
    movi a4, 524288
    and a5, a3, a4
    beqz a5, .exit_isr
    //movi a2, GPIO_STATUS_W1TC_REG
    //s32i a4, a2, 0

    l32r a2, recv_idx_ptr
    l32i a3, a2, 0
    slli a7, a3, 16

    movi a4, 100

    movi a2, GPIO_IN_REG
    l32i a3, a2, 0
    extui a2, a3, 18, 2
    bnei a2, 1, .exit_isr

.wait_j:
    movi a2, GPIO_IN_REG
    l32i a3, a2, 0
    extui a2, a3, 18, 2
    bnei a2, 2, .wait_j

    rsr.ccount a8
    addi a8, a8, 40

.wait0:
    rsr.ccount a3
    blt a3, a8, .wait0

    movi a4, 0
    movi a5, 128 // byte register
    movi a6, -6 // nzri 1 count

    rsr.ccount a8

.read_bit:
    addi a8, a8, 160

    // read pins
    movi a2, GPIO_IN_REG
    l32i a3, a2, 0
    extui a2, a3, 18, 2

    beqz a2, .finish

/*
    // update se0 counter
    addi a3, a7, 1
    movi a7, 0
    moveqz a7, a3, a2

    // exit on se0 >= 2 bits
    bgei a7, 2, .exit_isr
    beqz a2, ._wait
*/

    // 0 -> nzri 1 ; !0 -> nzri 0
    xor a4, a4, a2

    // insert bit
    srli a5, a5, 1
    addi a3, a5, 256
    moveqz a5, a3, a4

    // bit stuffing
    addi a3, a3, -256
    slli a3, a3, 1
    moveqz a5, a3, a6

    // update nzri 1 counter
    addi a3, a6, 1
    movi a6, -6
    moveqz a6, a3, a4
    bgei a6, 1, .exit_isr

    mov a4, a2

    extui a3, a5, 0, 1
    beqz a3, .skip_push

    // push byte
    srli a5, a5, 1
    l32r a2, recv_idx_ptr
    l32i a3, a2, 0
    l32r a2, recv_buf_ptr
    add a2, a2, a3
    s8i a5, a2, 0
    addi a3, a3, 1
    movi a2, 0x3FF
    and a3, a3, a2
    l32r a2, recv_idx_ptr
    s32i a3, a2, 0
    movi a5, 256
    addi a7, a7, 1
    memw

.skip_push:

._wait:
    rsr.ccount a3
    bge a3, a8, .read_bit
    j ._wait

.finish:
    extui a2, a7, 0, 16
    beqz a2, .exit_isr

    l32r a2, pckt_idx_ptr
    l32i a3, a2, 0
    l32r a2, pckt_buf_ptr
    slli a4, a3, 2
    add a2, a2, a4
    s32i a7, a2, 0
    addi a3, a3, 1
    movi a2, 0xF
    and a3, a3, a2
    l32r a2, pckt_idx_ptr
    s32i a3, a2, 0
    memw

.exit_isr:
    movi a2, GPIO_STATUS_W1TC_REG
    movi a4, 524288
    s32i a4, a2, 0
    memw

    movi a0, _l5_stack
    l32i a2, a0, 0
    l32i a3, a0, 4
    l32i a4, a0, 8
    l32i a5, a0, 12
    l32i a6, a0, 16
    l32i a7, a0, 20
    l32i a8, a0, 24

    rsr.excsave5 a0
    rfi 5