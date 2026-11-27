/* Two finite circular RMW sweeps per span in otherwise untouched KSEG0 RAM. */
.set noreorder
.text
.globl _start
_start:
.macro sweep name, span
    li $t0, 0x82000000
    li $t1, (\span * 2 / 64)
    li $t2, (\span - 1)
    move $t3, $zero
.globl \name\()_begin
\name\()_begin:
    addu $t4, $t0, $t3
    lw $t5, 0($t4)
    addiu $t5, $t5, 1
    sw $t5, 0($t4)
    addiu $t3, $t3, 64
    and $t3, $t3, $t2
    addiu $t1, $t1, -1
    bnez $t1, \name\()_begin
    nop
.globl \name\()_end
\name\()_end:
.endm
sweep l1, 16384
sweep l2, 262144
sweep ram, 16777216
    li $t0, 0xa0019000
    li $t1, 0x6fa5cace
    sync
    sw $t1, 0($t0)
    sync
1:  wait
    b 1b
    nop
