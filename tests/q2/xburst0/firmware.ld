ENTRY(_start)
SECTIONS
{
    . = 0xf4000000;
    .image : {
        KEEP(*(.vectors))
        *(.text .text.*)
        *(.rodata .rodata.*)
        *(.data .data.*)
    }
    ASSERT(SIZEOF(.image) <= 0x4000, "firmware overlaps the shared exchange")
    /DISCARD/ : { *(.MIPS.abiflags .reginfo .pdr .comment .note.* .eh_frame) }
}
