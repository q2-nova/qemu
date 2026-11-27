/*
 * Bare-metal peripheral integration fixture for the emulator only.
 * Feed one sector of numbered stereo samples from MSC2 to Audio DMA0.
 * The host can compare the captured digital frames without a filesystem,
 * codec, or synthetic audio callback on either processor.
 */
typedef unsigned int u32;
typedef unsigned short u16;
typedef unsigned char u8;
#define MMIO(type, address) (*(volatile type *)(address))
#define SD(reg) (0x13490000u + (reg))
#define AUDIO(reg) MMIO(u32, 0x134d0000u + (reg))

static int sd_command(unsigned command, u32 argument, unsigned flags)
{
    MMIO(u32, SD(0x30)) = 0xffffffffu;
    MMIO(u32, SD(0x08)) = argument;
    MMIO(u16, SD(0x0e)) = (command << 8) | flags;
    for (unsigned i = 0; i < 200000; i++) {
        u32 status = MMIO(u32, SD(0x30));
        if (status & (1u << 15)) {
            return 0;
        }
        if (status & 1) {
            return 1;
        }
    }
    return 0;
}

unsigned sector_to_pcm(void)
{
    volatile u32 *pcm = (void *)0x00220000;
    volatile u32 *desc = (void *)0x00221000;
    MMIO(u32, 0x100000a8) = (1u << 30) | 23; /* MSC2 clock from MPLL */
    MMIO(u8, SD(0x29)) = 0x0f;
    MMIO(u16, SD(0x2c)) = 7;
    MMIO(u32, SD(0x34)) = 0xffffffffu;
    if (!sd_command(0, 0, 0) || !sd_command(55, 0, 2) ||
        !sd_command(41, 0x41200000, 2) || !sd_command(2, 0, 1) ||
        !sd_command(3, 0, 2)) {
        return 1;
    }
    u32 rca = MMIO(u32, SD(0x10)) & 0xffff0000u;
    if (!rca || !sd_command(7, rca, 2) || !sd_command(16, 512, 2)) {
        return 2;
    }
    MMIO(u32, SD(0x04)) = (1u << 16) | 512;
    MMIO(u16, SD(0x0c)) = 0x12;
    if (!sd_command(17, 0, 0x22)) {
        return 3;
    }
    unsigned tries = 0;
    while (!(MMIO(u32, SD(0x24)) & (1u << 11))) {
        if (++tries >= 200000) {
            return 4;
        }
    }
    for (unsigned i = 0; i < 128; i++) {
        pcm[i] = MMIO(u32, SD(0x20));
    }
    desc[0] = 1 << 1; /* DMA transfer-end interrupt */
    desc[1] = (u32)pcm;
    desc[2] = 0;
    desc[3] = 128; /* 4 bytes per stereo S16 frame */
    __asm__ volatile("sync" ::: "memory");

    MMIO(u32, 0x1000007c) = (1u << 29) | (32u << 20) | 12500;
    AUDIO(0x6014) = 0x20311;
    AUDIO(0x6018) = (1u << 16) | 3;
    AUDIO(0x4020) = 9 << 10;
    AUDIO(0x4028) = 9 << 5;
    AUDIO(0x4000) = 1 << 9;
    AUDIO(0x1000) = 64;
    AUDIO(0x1008) = 1 << 16;
    AUDIO(0x1004) = 1;
    AUDIO(0x2000) = 0x1301;
    AUDIO(0x14) = (u32)desc;
    AUDIO(0x08) = 1;
    /* The host starts the transmitter after observing the firmware's WAIT.
     * The FIFO fits half a descriptor, so DMA cannot complete until it drains. */
    return 0;
}
