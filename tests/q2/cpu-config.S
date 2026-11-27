/* XBurst2 CP0 and functional VTLB probes, one result block per logical CPU.
 * This does not model FTLB, cache storage, coherency or SMT timing.
 */
.set noreorder
.set mips32r5
.text
.globl _start
_start:
    mfc0 $8, $15, 1
    andi $8, $8, 1
    sll $8, $8, 8
    li $16, 0x80008000
    addu $16, $16, $8
    sw $0, 152($16)
    mfc0 $9, $16, 1
    sw $9, 0($16)
    li $9, -1
    mtc0 $9, $16, 1
    ehb
    mfc0 $9, $16, 1
    sw $9, 4($16)
    mfc0 $9, $16, 3
    sw $9, 12($16)
    li $9, -1
    mtc0 $9, $16, 3
    ehb
    mfc0 $9, $16, 3
    sw $9, 16($16)
    mfc0 $9, $16, 4
    sw $9, 20($16)
    li $9, -1
    mtc0 $9, $16, 4
    ehb
    mfc0 $9, $16, 4
    sw $9, 24($16)
    mfc0 $9, $16, 5
    sw $9, 28($16)
    li $9, -1
    mtc0 $9, $16, 5
    ehb
    mfc0 $9, $16, 5
    sw $9, 32($16)
    mtc0 $0, $16, 5
    ehb
    mfc0 $9, $16, 5
    sw $9, 36($16)
    mfc0 $9, $5, 1
    sw $9, 40($16)
    mtc0 $0, $5, 1
    ehb
    mfc0 $9, $5, 1
    sw $9, 44($16)
    li $9, -1
    mtc0 $9, $5, 1
    ehb
    mfc0 $9, $5, 1
    sw $9, 48($16)
    mfc0 $9, $15
    sw $9, 52($16)
    mfc0 $9, $1
    sw $9, 56($16)
    li $9, 30
    mtc0 $9, $6
    ehb
    mfc0 $9, $1
    sw $9, 60($16)
    mtc0 $0, $6
    li $10, 0
.macro scratch sel
    li $9, 0x12340000 + \sel
    mtc0 $9, $31, \sel
    ehb
    mfc0 $11, $31, \sel
    xor $11, $11, $9
    or $10, $10, $11
.endm
    scratch 2
    scratch 3
    scratch 4
    scratch 5
    scratch 6
    scratch 7
    sw $10, 64($16)

    /* Handler at the normal general-exception vector, code remains unmapped. */
    la $8, handler
    la $9, handler_end
    li $10, 0x80000180
1:  lw $11, 0($8)
    sw $11, 0($10)
    addiu $8, $8, 4
    bne $8, $9, 1b
    addiu $10, $10, 4
    sync
    li $8, 0x80000000
    mtc0 $8, $15, 1
    mtc0 $0, $12
    ehb
    li $8, 0x80200000
    li $9, 0x11223344
    sw $9, 0($8)
    li $9, 0x55667788
    sw $9, 4096($8)
    li $8, 31
    mtc0 $8, $0
    mtc0 $0, $5
    li $8, 0x00400012
    mtc0 $8, $10
    li $8, 0x8016
    mtc0 $8, $2
    li $8, 0x8056
    mtc0 $8, $3
    ehb
    tlbwi
    ehb
    tlbp
    ehb
    mfc0 $8, $0
    sw $8, 68($16)
    tlbr
    ehb
    mfc0 $8, $2
    sw $8, 72($16)
    mfc0 $8, $3
    sw $8, 76($16)
    li $8, 0x00400000
    lw $9, 0($8)
    sw $9, 80($16)
    lw $9, 4096($8)
    sw $9, 84($16)
    li $9, 0x00400034
    mtc0 $9, $10
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    sw $9, 88($16)
    /* Global pair ignores the ASID; TLBINV must preserve global entries. */
    li $9, 31
    mtc0 $9, $0
    li $9, 0x00400012
    mtc0 $9, $10
    li $9, 0x8017
    mtc0 $9, $2
    li $9, 0x8057
    mtc0 $9, $3
    ehb
    tlbwi
    li $9, 0x00400034
    mtc0 $9, $10
    ehb
    .word 0x42000003 /* TLBINV */
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    sw $9, 92($16)
    /* Valid but read-only even page: store raises Mod, preserves data. */
    li $9, 0x8012
    mtc0 $9, $2
    li $9, 0x8056
    mtc0 $9, $3
    ehb
    tlbwi
    ehb
    sw $0, 0($8)
    lw $9, 96($16)
    sw $9, 104($16)
    lw $9, 100($16)
    sw $9, 108($16)
    li $9, 0x80008016
    mtc0 $9, $2
    ehb
    tlbwi
    ehb
    lw $9, 0($8)
    lw $9, 96($16)
    sw $9, 112($16)
    lw $9, 100($16)
    sw $9, 116($16)
    .word 0x42000003 /* TLBINV */
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    sw $9, 120($16)
    li $9, 31
    mtc0 $9, $0
    li $9, 0x8017
    mtc0 $9, $2
    li $9, 0x8057
    mtc0 $9, $3
    ehb
    tlbwi
    ehb
    .word 0x42000004 /* TLBINVF */
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    sw $9, 124($16)
    li $9, -1
    mtc0 $9, $2
    ehb
    mfc0 $9, $2
    sw $9, 128($16)
    li $8, 0x80200000
    lw $9, 0($8)
    sw $9, 132($16)
    /* FP64/NaN2008 and MSA stay usable after narrowing capabilities. */
    li $9, 0x24000000
    mtc0 $9, $12
    li $9, 0x08000000
    mtc0 $9, $16, 5
    ehb
    .set fp=64
    cfc1 $9, $31
    sw $9, 136($16)
    mtc1 $0, $f0
    li $9, 0x3ff00000
    mthc1 $9, $f0
    add.d $f2, $f0, $f0
    mfc1 $9, $f2
    sw $9, 140($16)
    mfhc1 $9, $f2
    sw $9, 144($16)
    .set msa
    ldi.w $w4, 42
    copy_s.w $9, $w4[3]
    sw $9, 148($16)
    mtc0 $0, $16, 5
    li $9, 0x800 /* unmasked mailbox IP3, IE remains clear */
    mtc0 $9, $12
    ehb
    li $9, 0x43505531
    sw $9, 8($16)
    sync
    wait
    mfc0 $9, $12
    sw $9, 156($16)
    mtc0 $0, $12
    ehb
    li $9, 1
    sw $9, 152($16)
2:  wait
    b 2b
    nop
handler:
    mfc0 $26, $13
    sw $26, 96($16)
    mfc0 $26, $8
    sw $26, 100($16)
    mfc0 $26, $14
    addiu $26, $26, 4
    mtc0 $26, $14
    ehb
    eret
    nop
handler_end:
