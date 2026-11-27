/* Q2 bare-metal alias, actual peripheral DMA, CACHE and refresh probe. */
.set noreorder
.set mips32r5
.text
.globl _start
#ifdef MSC2
#define DMA_START 4
#define STORAGE_BASE 0xb3490000
#define STORAGE_STATUS 0x30
#else
#define DMA_START 1
#define STORAGE_BASE 0xb3440000
#define STORAGE_STATUS 0x68
#endif
#define DMA_END (DMA_START + 64)

.macro set_k0 mode
    mfc0 $8, $16
    li $9, -8
    and $8, $8, $9
    ori $8, $8, \mode
    mtc0 $8, $16
    ehb
.endm

_start:
    set_k0 3
    li $16, 0x87f00100            /* cached alias */
    li $17, 0xa7f00100            /* uncached alias of the same 96 bytes */
    li $18, 0xa0008000            /* observations, outside the fixture page */
    li $19, STORAGE_BASE
    sw $0, 0($18)
    sw $0, 48($18)

    li $8, 0x11223344
    move $9, $17
    addiu $10, $17, 96
1:  sw $8, 0($9)
    addiu $9, $9, 4
    bne $9, $10, 1b
    nop
    jal maintain
    nop

#ifdef MSC2
    jal sd_init
    nop
    move $4, $0
    jal sd_read
    nop
#else
    li $8, 0x1f
    sw $8, 0x70($19)              /* mask SFC interrupt */
    li $8, 0x4040
    sw $8, 0x00($19)              /* CDT and DMA modes */
    li $8, 64
    sw $8, 0x2c($19)
    li $8, 0x07f00101
    sw $8, 0x60($19)              /* unaligned DMA edges */
    sw $0, 0x80($19)
    sw $0, 0x84($19)
    li $8, 0xc0
    sw $8, 0x88($19)
    sw $0, 0x90($19)              /* DMA directly via MEM_ADDR */

    li $8, 0x80000001
    sw $8, 0x800($19)             /* PAGE READ from ROW; chain */
    li $8, 0x0d000013
    sw $8, 0x804($19)
    li $8, 0x80000002
    sw $8, 0x810($19)             /* GET FEATURE at STA0; chain */
    li $8, 0x0700000f
    sw $8, 0x814($19)             /* poll for OIP clear */
    sw $0, 0x818($19)
    li $8, 1
    sw $8, 0x81c($19)
    sw $0, 0x820($19)             /* READ CACHE from COL; final */
    li $8, 0x0d010003
    sw $8, 0x824($19)
    li $8, 0x80000000
    sw $8, 0x7c($19)
    li $8, 1
    sw $8, 0x64($19)

#endif

    /* Select an explicit in-flight load. The tail line stays cold. */
    lw $8, 4($16)
    sw $8, 4($18)
    lw $8, 36($16)
    sw $8, 8($18)
    lw $8, STORAGE_STATUS($19)
    sw $8, 12($18)
    jal complete
    nop

    lw $8, 4($16)
    sw $8, 16($18)
    lw $8, 4($17)
    sw $8, 20($18)
    lw $8, 64($16)
    sw $8, 24($18)
    cache 0x13, 0($16)            /* Hit_Invalidate_SD, no L1 invalidate */
    sync
    lw $8, 4($16)
    sw $8, 28($18)

    li $8, 0xb2200000
    la $9, cpu1
    sw $9, 0xf00($8)
    sw $0, 0x40($8)
1:  lw $8, 48($18)
    beqz $8, 1b
    nop
    sync

    set_k0 2
    lw $8, 4($16)
    sw $8, 32($18)                /* same virtual address, uncached */
    set_k0 3
    lw $8, 4($16)
    sw $8, 36($18)

    jal maintain
    nop
    lw $8, 4($16)
    sw $8, 52($18)
    lw $8, 36($16)
    sw $8, 56($18)
    lw $8, 4($17)
    sw $8, 60($18)

    /*
     * Read the complete DMA range from KSEG1 before the first cached
     * store. Scratch has the same alignment as the tested range.
     */
    li $20, 0xa0009000
    li $8, DMA_START
1:  addu $9, $17, $8
    lbu $10, 0($9)
    addu $9, $20, $8
    sb $10, 0($9)
    addiu $8, $8, 1
    sltiu $9, $8, DMA_END
    bnez $9, 1b
    nop

#ifndef MSC2
    lbu $8, 1($20)
    sb $8, 1($16)
    lhu $8, 2($20)
    sh $8, 2($16)
#endif
    li $8, 4
1:  addu $9, $20, $8
    lw $10, 0($9)
    addu $9, $16, $8
    sw $10, 0($9)
    addiu $8, $8, 4
#ifdef MSC2
    sltiu $9, $8, DMA_END
#else
    sltiu $9, $8, 64
#endif
    bnez $9, 1b
    nop
#ifndef MSC2
    lbu $8, 64($20)
    sb $8, 64($16)
#endif
    sync

    /* Publish all cached bytes including the two adjacent sentinels. */
    move $8, $0
1:  addu $9, $16, $8
    lbu $10, 0($9)
    addu $9, $18, $8
    sb $10, 96($9)
    addiu $8, $8, 1
    sltiu $9, $8, 96
    bnez $9, 1b
    nop

    /* A second real DMA write to the same range tests one-shot replay. */
#ifdef MSC2
    li $4, 512                   /* byte address of sector 1 on SDSC */
    jal sd_read
    nop
#else
    li $8, 0x1f
    sw $8, 0x6c($19)
    li $8, 64
    sw $8, 0x80($19)
    li $8, 0x80000002
    sw $8, 0x7c($19)              /* READ CACHE only, new column */
    li $8, 1
    sw $8, 0x64($19)
#endif
    jal complete
    nop
    lw $8, 4($16)
    sw $8, 64($18)
    jal maintain
    nop
    lw $8, 4($16)
    sw $8, 68($18)
    lw $8, 4($17)
    sw $8, 72($18)
    sync
    li $8, 0x43414348
    sw $8, 0($18)
1:  b 1b
    nop

maintain:
    cache 0x17, 0($16)            /* partial L2 edges */
    cache 0x17, 64($16)
    sync
    cache 0x15, 0($16)            /* partial first L1 line */
    cache 0x11, 32($16)           /* wholly written middle line */
    cache 0x15, 64($16)           /* partial last L1 line */
    sync
    jr $31
    nop

complete:
    lw $8, STORAGE_STATUS($19)
#ifdef MSC2
    andi $8, $8, 2
#else
    andi $8, $8, 0x10
#endif
    beqz $8, complete
    nop
    jr $31
    nop

cpu1:
    set_k0 3
    li $16, 0x87f00100
    li $17, 0xa7f00100
    li $18, 0xa0008000
    lw $8, 4($16)
    sw $8, 40($18)
    lw $8, 4($17)
    sw $8, 44($18)
    sync
    li $8, 1
    sw $8, 48($18)
1:  b 1b
    nop

#ifdef MSC2
/* Issue an MSC2/SDHCI command and wait for its command-complete interrupt. */
.macro card_command command, response, argument=0
    li $4, \argument
    li $5, (\command << 8) | \response
    jal sd_command
    nop
.endm

sd_init:
    move $21, $31
    li $8, 0xb00000a8
    li $9, 0x40000017
    sw $9, 0($8)                 /* MSC2 clock from MPLL */
    li $8, 0x0f
    sb $8, 0x29($19)             /* bus power on */
    li $8, 7
    sh $8, 0x2c($19)             /* enable internal and SD clock */
    li $8, -1
    sw $8, 0x34($19)             /* all normal/error status bits */
    card_command 0, 0
    card_command 55, 2
    card_command 41, 2, 0x00200000 /* SDSC */
    card_command 2, 1
    card_command 3, 2
    lw $4, 0x10($19)
    srl $4, $4, 16
    sll $4, $4, 16
    li $5, 0x0702
    jal sd_command
    nop
    card_command 16, 2, 512
    jr $21
    nop

sd_command:
    li $8, -1
    sw $8, 0x30($19)
    sw $4, 0x08($19)
    sh $5, 0x0e($19)
1:  lhu $8, 0x30($19)
    andi $8, $8, 1
    beqz $8, 1b
    nop
    jr $31
    nop

sd_read:
    li $8, 0xa000a000
    li $9, 0x00400021
    sw $9, 0($8)                 /* 64 bytes, transfer + valid */
    li $9, 0x07f00104
    sw $9, 4($8)                 /* first 64 bytes go to the probe window */
    li $9, 0x01c00023
    sw $9, 8($8)                 /* 448 bytes, transfer + valid + end */
    li $9, 0x07f00800
    sw $9, 12($8)                /* remaining sector bytes go elsewhere */
    sync
    li $8, -1
    sw $8, 0x30($19)
    li $8, 0xa000
    sw $8, 0x58($19)             /* ADMA system address */
    li $8, 0x10
    sb $8, 0x28($19)             /* ADMA2 32-bit */
    li $8, 0x00010200
    sw $8, 0x04($19)             /* one block of 512 bytes */
    sw $4, 0x08($19)
    li $8, 0x11220013
    sw $8, 0x0c($19)             /* CMD17 with data; read + DMA + block count */
    jr $31
    nop
#endif
