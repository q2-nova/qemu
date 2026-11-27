/* XBurst2 architectural FTLB probes. Unmapped code/data, synthetic mappings. */
.set noreorder
.set mips32r5
.text
.globl _start
.macro invall
    .word 0x42000004
    ehb
.endm
.macro probe vpn, offset
    li $9, \vpn
    mtc0 $9, $10
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    sw $9, \offset($16)
.endm
.macro fill vpn
    li $9, \vpn
    mtc0 $9, $10
    ehb
    tlbwr
    ehb
.endm
_start:
    mfc0 $8, $15, 1
    andi $8, $8, 1
    sll $8, $8, 10
    li $16, 0x8000a000
    addu $16, $16, $8
    sw $0, 8($16)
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
    mtc0 $0, $6
    ehb
    mfc0 $9, $16
    sw $9, 0($16)
    mfc0 $9, $16, 4
    sw $9, 4($16)
    li $9, 287
    mtc0 $9, $0
    ehb
    tlbr
    ehb
    mfc0 $9, $10
    sw $9, 12($16) /* reset invalidates final FTLB entry */
    /* A core reset preserves the shared CCU feature controls. */
    li $8, 0xb2200fe0
    lw $9, 0($8)
    sw $9, 128($16)
    li $9, 31
    mtc0 $9, $6
    mtc0 $0, $5
    li $9, 0x8016
    mtc0 $9, $2
    li $9, 0x8056
    mtc0 $9, $3
    fill 0x04000001
    probe 0x04000001, 132
    sw $0, 0($8)
    mtc0 $0, $6
    invall
    mtc0 $0, $5
    li $9, 0x8016
    mtc0 $9, $2
    li $9, 0x8056
    mtc0 $9, $3
    fill 0x0407e001
    probe 0x0407e001, 16
    fill 0x040fe001
    probe 0x040fe001, 20
    fill 0x0417e001
    probe 0x0417e001, 24
    fill 0x041fe001
    probe 0x041fe001, 28
    li $8, 0x80200000
    li $9, 0x13579bdf
    sw $9, 0($8)
    li $9, 0x2468ace0
    sw $9, 4096($8)
    li $8, 0x0407e000
    lw $9, 0($8)
    sw $9, 32($16)
    lw $9, 4096($8)
    sw $9, 36($16)
    li $8, 0x040fe000
    lw $9, 0($8)
    li $8, 0x0417e000
    lw $9, 0($8)
    li $8, 0x041fe000
    lw $9, 0($8)
    li $8, 0x0407e000
    lw $9, 0($8) /* repeat hit must also change LRU */
    fill 0x0427e001
    probe 0x040fe001, 40 /* evicted second way */
    probe 0x0407e001, 44
    probe 0x0417e001, 48
    probe 0x0427e001, 52
    probe 0x041fe001, 56
    /* All 256 slots, indexed writes and probes agree on set/way numbering. */
    invall
    li $8, 0
2:  addiu $9, $8, 32
    mtc0 $9, $0
    sll $9, $8, 13
    lui $10, 0x1000
    or $9, $9, $10
    ori $9, $9, 1
    mtc0 $9, $10
    ehb
    tlbwi
    addiu $8, $8, 1
    sltiu $9, $8, 256
    bnez $9, 2b
    nop
    li $8, 0
    li $11, 0
3:  sll $9, $8, 13
    lui $10, 0x1000
    or $9, $9, $10
    ori $9, $9, 1
    mtc0 $9, $10
    ehb
    tlbp
    ehb
    mfc0 $9, $0
    addiu $10, $8, 32
    xor $9, $9, $10
    or $11, $11, $9
    addiu $8, $8, 1
    sltiu $9, $8, 256
    bnez $9, 3b
    nop
    sw $11, 60($16)
    probe 0x10000002, 64 /* ASID miss */
    li $9, 287
    mtc0 $9, $0
    li $9, 0x101fe001
    mtc0 $9, $10
    li $9, 0x8017
    mtc0 $9, $2
    li $9, 0x8057
    mtc0 $9, $3
    ehb
    tlbwi
    .word 0x42000003 /* invalidate non-global current ASID */
    ehb
    probe 0x10000001, 68
    probe 0x101fe002, 72
    invall
    probe 0x101fe002, 76
    /* Fixed 16 KiB page mode: set from VPN[20:15]. */
    li $9, 0xe0fcc226
    mtc0 $9, $16, 4
    ehb
    mfc0 $9, $16, 4
    sw $9, 80($16)
    li $9, 0x6000
    mtc0 $9, $5
    li $9, 0x8016
    mtc0 $9, $2
    li $9, 0x8116
    mtc0 $9, $3
    fill 0x060f8001
    probe 0x060f8001, 84
    li $8, 0x80204000
    li $9, 0x76543210
    sw $9, 0($8)
    li $8, 0x060fc000
    lw $9, 0($8)
    sw $9, 88($16)
    tlbr
    ehb
    mfc0 $9, $5
    sw $9, 92($16)
    /* Wired constrains VTLB random replacement, not FTLB. */
    li $9, 31
    mtc0 $9, $6
    li $9, 0x1e000
    mtc0 $9, $5
    fill 0x07000001
    probe 0x07000001, 104
    /* Wrong fixed page size and mismatching set both raise Machine Check. */
    li $9, 63
    mtc0 $9, $0
    li $9, 0x060f8001
    mtc0 $9, $10
    mtc0 $0, $5
    sw $0, 96($16)
    ehb
    tlbwi
    ehb
    lw $9, 96($16)
    sw $9, 108($16)
    li $9, 0x6000
    mtc0 $9, $5
    li $9, 64
    mtc0 $9, $0
    sw $0, 96($16)
    ehb
    tlbwi
    ehb
    lw $9, 96($16)
    sw $9, 112($16)
    /* An EHINV write is legal even with a mismatching set/page mask. */
    li $9, 0x400
    mtc0 $9, $10
    mtc0 $0, $5
    sw $0, 96($16)
    ehb
    tlbwi
    ehb
    lw $9, 96($16)
    sw $9, 116($16)
    /* CFCR disables FTLB allocation; 4 KiB refill goes to Wired VTLB slot. */
    invall
    li $8, 0xb2200fe0
    li $9, 4
    sw $9, 0($8)
    li $9, 0xe0fcc126
    mtc0 $9, $16, 4
    fill 0x08000001
    probe 0x08000001, 120
    sw $0, 0($8)
    li $9, 32
    mtc0 $9, $0
    sw $0, 96($16)
    ehb
    tlbwi /* duplicate VTLB/FTLB VPN+ASID */
    ehb
    lw $9, 96($16)
    sw $9, 124($16)
    invall
    mtc0 $0, $6
    /* Leave a live final slot to verify warm reset invalidation. */
    li $9, 287
    mtc0 $9, $0
    li $9, 0x101fe001
    mtc0 $9, $10
    ehb
    tlbwi
    li $9, 0x46544c42
    sw $9, 8($16)
    sync
4:  wait
    b 4b
    nop
handler:
    mfc0 $26, $13
    sw $26, 96($16)
    mfc0 $26, $14
    addiu $26, $26, 4
    mtc0 $26, $14
    ehb
    eret
    nop
handler_end:
