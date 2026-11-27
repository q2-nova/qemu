/* Standalone directed X2000 MCU instruction probe. The host reads the results
 * through the other TCSM aperture. Each IRQ runs the actual exception vector. */
.set noreorder
.set noat
.section .text
.globl _start
_start:
    b start
     nop
.org 0x100
    b interrupt
     nop

start:
    li $s0, 0xf4007000
    li $s1, 0x13421000
    li $s2, 0x10000000
    mfc0 $t0, $12
    sw $t0, 4($s0)
    lw $t0, 36($s0)
    beqz $t0, normal
     nop
    /* Deliberately issue an unavailable COP1 instruction. Only the MCU
     * may stop; the next AP reset must recover it. */
    .word 0x46000000
normal:
    lw $t0, 64($s0)
    bnez $t0, wait_probe
     nop
    li $t0, 0x06000001
    mtc0 $t0, $12
    ehb
    li $t0, 1
    mtc0 $t0, $12
    ehb
    mfc0 $t1, $12
    sw $t1, 40($s0)
    li $t0, -1
    mtc0 $t0, $12, 1   /* read-only IntCtl */
    mtc0 $t0, $13       /* read-only Cause */
    ehb
    mfc0 $t0, $12, 1
    sw $t0, 44($s0)
    mfc0 $t0, $13
    sw $t0, 48($s0)
    ehb
    li $t1, 0x13572468
    sw $t1, 0xffc($s0)
    /* Copy a challenge via the system bus and back through the local aperture. */
    li $t0, 0x00210000
    lw $t1, 0($t0)
    nor $t1, $t1, $zero
    sw $t1, 4($t0)
    sw $t1, 8($s0)
    sw $zero, 0x2c($s1)  /* DCIRQM, controlled by MCU */
    lw $t0, 32($s0)
    beqz $t0, ready
     nop
    /* Generate a masked local software request, then allow its delivery. */
    li $t1, 8
    sw $t1, 0x20($s1)
    sw $zero, 0x24($s1)
ready:
    lw $t0, 52($s0)
    beqz $t0, publish_ready
     nop
    li $sp, 0xf4006ff0
    jal sector_to_pcm
     nop
    sw $v0, 56($s0)
publish_ready:
    li $t0, 0x58423030
    sw $t0, 0($s0)
idle:
    wait
    b idle
     nop

/* The host drives the event through the indicated firmware window.
 * Mode 1 enters WAIT with IE clear. Mode 2 waits to enable IE until the
 * source is pending. Modes 3 and 4 exercise IRQs after a check for work.
 * Mode 5 marks each of eight instructions after WAIT. */
wait_probe:
    mtc0 $zero, $12
    ehb
    li $t1, 1
    li $t2, 5
    beq $t0, $t2, dispatch_window_probe
     nop
    sltiu $t2, $t0, 3
    beqz $t2, lost_wake_setup
     nop
    bne $t0, $t1, before_wait_probe
     nop
    sw $t1, 68($s0)
    wait
    sw $t1, 76($s0)  /* detect a resume without exception */
    b idle
     nop

before_wait_probe:
    la $t2, before_wait
    sw $t2, 80($s0)
    sw $t0, 68($s0)
1:
    lw $t2, 72($s0)
    beqz $t2, 1b
     nop
    mfc0 $t2, $12, 1
    sw $t2, 84($s0)
    mtc0 $t1, $12
    ehb
before_wait:
    wait
    b idle
     nop

lost_wake_setup:
    la $t2, lost_wake_check
    sw $t2, 80($s0)
    la $t2, lost_wake_window_end
    sw $t2, 84($s0)
    mtc0 $t1, $12
    ehb
lost_wake_check:
    lw $t2, 12($s0)
    bnez $t2, handle_work
     nop
    sw $t0, 68($s0)
1:
    lw $t2, 72($s0)  /* ensure the handler runs after the check */
    beqz $t2, 1b
     nop
    wait
lost_wake_window_end:
    b lost_wake_check
     nop
handle_work:
    sw $t2, 76($s0)
    b idle
     nop

dispatch_window_probe:
    la $t2, dispatch_window_wait
    sw $t2, 80($s0)
    li $t2, 2
    li $t3, 3
    li $t4, 4
    li $t5, 5
    li $t6, 6
    li $t7, 7
    li $t8, 8
    mtc0 $t1, $12
    ehb
    sw $t0, 68($s0)
dispatch_window_wait:
    wait
    sw $t1, 100($s0)
    sw $t2, 100($s0)
    sw $t3, 100($s0)
    sw $t4, 100($s0)
    sw $t5, 100($s0)
    sw $t6, 100($s0)
    sw $t7, 100($s0)
    sw $t8, 100($s0)
    b idle
     nop

interrupt:
    lw $k1, 100($s0)
    sw $k1, 104($s0)
    mfc0 $k0, $12, 1
    sw $k0, 16($s0)
    mfc0 $k1, $14
    sw $k1, 20($s0)
    mfc0 $k1, $13
    sw $k1, 24($s0)
    mfc0 $k1, $12
    sw $k1, 60($s0)
    lw $k1, 12($s0)
    addiu $k1, $k1, 1
    sw $k1, 12($s0)
    sw $zero, 0xbc($s2) /* deassert CPM software interrupt */
    sw $zero, 0x20($s1) /* deassert PDMA soft interrupt */
    li $k1, 0x10001000
    lw $k1, 0x48($k1)
    sw $k1, 88($s0)
    andi $k0, $k1, 0x4000 /* UART1 is INTC4 source 46 */
    beqz $k0, rtc_irq
     nop
    li $k0, 0x10031000
    lw $k1, 8($k0) /* observe UART interrupt identification, then mask the source */
    sw $zero, 4($k0)
    sw $k1, 108($s0)
    lw $k1, 88($s0)
rtc_irq:
    andi $k1, $k1, 1 /* RTC update is INTC4 source 32 */
    beqz $k1, audio_irq
     nop
    li $k1, 0x10003000
    li $k0, 0xa55a
    sw $k0, 0x3c($k1)
    li $k0, 0x21 /* RTCEN | UIE, clear the update flag */
    sw $k0, 0($k1)
audio_irq:
    li $k1, 0x10001000
    lw $k0, 0x3c($k1)
    sw $k0, 92($s0)
    andi $k0, $k0, 1 /* audio DMA is INTC4 source 0 */
    beqz $k0, 1f
     nop
    li $k1, 0x134d0000
    lw $k0, 0x0c($k1)
    sw $k0, 96($s0)
    sw $k0, 0x0c($k1)  /* write-one-to-clear DMA channel status */
1:
    lw $k0, 16($s0)
    sw $k0, 0x34($s1)   /* signal XBurst2 using normal mailbox */
    lw $k1, 64($s0)
    addiu $k1, $k1, -4
    bnez $k1, return_from_irq
     nop
    mfc0 $k0, $14
    la $k1, lost_wake_check
    sltu $k1, $k0, $k1
    bnez $k1, return_from_irq
     nop
    la $k1, lost_wake_window_end
    sltu $k1, $k0, $k1
    beqz $k1, return_from_irq
     nop
    la $k0, lost_wake_check
    mtc0 $k0, $14
    ehb
return_from_irq:
    eret
     nop
