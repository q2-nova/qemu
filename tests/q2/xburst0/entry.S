#include "abi.h"

    .set noreorder
    .section .vectors,"ax",@progbits
    .globl _start
_start:
    b start
     nop
    .org 0x100
    b interrupt
     nop

    .text
start:
    mtc0 $zero, $12
    ehb
    li $sp, TCSM_LOCAL + MCU_STACK_TOP
    jal firmware
     nop
1:  b 1b
     nop

interrupt:
    li $k0, MCU_SHARED
    mfc0 $k1, $12, 1
    sw $k1, IRQ_INTCTL_OFF($k0)
    mfc0 $k1, $14
    sw $k1, IRQ_EPC_OFF($k0)
    li $k0, MCU_CPM
    sw $zero, SFTINT_OFF($k0)
    li $k0, MCU_SHARED
    lw $k1, IRQ_COUNT_OFF($k0)
    addiu $k1, $k1, 1
    sw $k1, IRQ_COUNT_OFF($k0)
    sync

    # If IRQ was taken after the final count check, resume after WAIT.
    mfc0 $k1, $14
    la $k0, mcu_wait
    subu $k1, $k0, $k1
    sltiu $k1, $k1, 9
    beqz $k1, 2f
     nop
    addiu $k0, $k0, 4
    mtc0 $k0, $14
    ehb
2:  eret
     nop

    .globl idle_until_irq
idle_until_irq:
    lw $v0, IRQ_COUNT_OFF($a0)
    bne $v0, $a1, 3f
     nop
mcu_wait:
    wait
3:  jr $ra
     nop
