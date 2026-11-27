Shanling Q2 (``q2``)
====================

The Shanling Q2 is a portable music player built on the Ingenic X2000 SoC,
which has one XBurst2 core with two logical CPUs and a separate XBurst0
microcontroller core. The ``q2`` machine of ``qemu-system-mipsel`` boots the
unmodified stock kernel and root filesystem and mainline Linux built for the
board, and keeps a per-component energy model on the virtual clock. Register
layouts follow the stock Q2 kernel drivers, the Ingenic X2000 SDK, the X2000
programming manual and the component datasheets named below. Build and test
usage is in ``tests/q2/README.md``.

Supported devices
-----------------

The machine has two XBurst2 CPUs (``-smp 2`` is fixed), a board-owned
XBurst0 CPU and 128 MiB of RAM by default. INTC is the interrupt controller
source number.

=================  ===========  ======  ==============================================
Block              Base         INTC    Registers and behavior
=================  ===========  ======  ==============================================
CPM                0x10000000   33      CPCCR +0x00, PLLs +0x10/+0x14/+0x18, CLKGR0/1 +0x20/+0x28, OPCR +0x24, SFTINT +0xBC; PLL = 24 MHz / (N x OD) x M x 2
Wake INTC          0x10001000           System-sleep wake masks, clock gate CLKGR1[26]; DMR0/1 +0x40/+0x44 route sources to the XBurst0
Watchdog (TCU)     0x10002000           TDR +0x0, TCER +0x4, TCNT +0x8, TCSR +0xC, stop bit 16 at +0x1C/+0x2C/+0x3C; expiry resets the machine
RTC                0x10003000   32      RTCCR +0x00, RTCSR +0x04, RTCSAR +0x08, HCR +0x20 (power off), WENR +0x3C (key 0xA55A)
GPIO A-E           0x10010000   17-n    0x100 per port: PIN +0x00, INT/MSK/PAT1/PAT0 +0x10-+0x40, FLG +0x50, EDG +0x70; Port Z +0x700, apply +0x7F0
UART0-9            0x10030000   47-n    16550 (``serial-mm``), 0x1000 apart, register shift 2, 64-byte FIFO, clocked shifter
I2C0-5             0x10050000   61-n    DesignWare master: TAR +0x04, DC +0x10 (STOP bit 9, RESTART bit 10), ENB +0x6C, TXABRT +0x80
SADC               0x10070000   11      ADENA +0x00, mask +0x08, W1C status +0x0C, six 10-bit results, two per word, at +0x10-+0x18
DSI host, PHY      0x10075000           Synopsys DSI command path, PHY at 0x10077000; the panel tracks DCS sleep and display state
OST                0x12000000           64-bit 24 MHz clocksource (OSTCNTH/L +0x0C/+0x10); per-core timers at 0x12100000 + 0x100n (OSTFR +0x0C, OSTDFR +0x14), CP0 IP4
CCU                0x12200000           CSSR +0x20, CSRR +0x40, PIMR/MIMR/OIMR +0x120/+0x160/+0x1A0, RER +0xF00, CFCR +0xFE0, mailboxes +0x1000 (CP0 IP3)
Core INTC          0x12300000           0x100 per core, two groups of ICSR/ICMR/ICMSR/ICMCR/ICPR; CP0 IP2
CPU TCSM           0x12400000           64 KiB RAM
DDR controller     0x13010000           Also at 0x134F0000; self-refresh, PHY and calibration handshakes complete at once
DPU                0x13050000   31      FRM_ADDR +0x0, CTRL +0x2000, ST/CLR_ST +0x2004/+0x2008, INT_FLAG +0x2010, CHAIN_SITE +0x2200, TFT +0x9000
PDMA, MCU TCSM     0x13420000   5       DMCS +0x1030, DMNMB +0x1034, DMINT +0x103C; 32 KiB SRAM at 0x13422000
SFC                0x13440000   7       GLB0 +0x00, TRIG +0x64, SR +0x68, CMD_IDX +0x7C, DES_ADDR +0x90, CDT +0x800, FIFO +0x1000
MSC1, MSC2         0x13460000   36, 48  QEMU SDHCI 3.00 with ADMA2, write-protect inverted; MSC2 at 0x13490000; MSC1 has no card
PWM                0x134C0000           16 channels: EN +0x18, UP +0x20, WCFG +0xB0 + 4n (high 31:16, low 15:0); channel 0 drives the backlight
Audio              0x134D0000   0       DMA channels 0x18 apart, AIPR +0x110, FIFOs +0x1000, converters +0x2000, DSP +0x4000, BAIC +0x5000
USB OTG            0x13500000   1       DWC2 device mode, buffer and descriptor DMA, GSNPSID 0x4F54300A; PHY at 0x10078000 stores written values
=================  ===========  ======  ==============================================

Board devices:

- AXP2101 PMIC at 0x34 on a bit-banged bus (SDA PC24, SCL PC23): chip ID
  0x4A, battery voltage 0x34/0x35, charge 0xA4, VBUS from the USB cable,
  ALDO3 (0x90) powers the touchscreen. CW2015 fuel gauge at I2C0 0x62.
- Four CS43131 control endpoints at I2C5 0x30-0x33 (Cirrus DS1155F2): three
  address bytes and a control byte, register defaults, PB14 board reset,
  1.5 ms access holdoff, crystal and PLL ready after 6.5 ms and 1 ms.
- CST816T scroll wheel on I2C2 (0x15, boot 0x6A; reset PB20, interrupt
  PB21): position at register 0x21, 10 ms scans, 30 ms boot window.
- CST8xxT touchscreen on I2C3 (same addresses; reset PA14, interrupt PA15):
  15-byte report at register 0x00, one contact.
- Buttons PE31 power, PB17 down, PB16 previous, PB18 up (active low), PE26
  next (active high); jack detect PA07 3.5 mm, PA08 4.4 mm (low = plugged);
  PA13 panel reset, PA12 microSD power, PD01 and PD20 radio enables.

CPU and caches
--------------

``-cpu XBurst2`` reports PRId 0x00132000 (company 0x13, implementation
0x20, revision byte 0): MIPS32r5 with FP64, NaN-2008 and MSA. The MMU has 32
paired VTLB entries and 256 paired FTLB entries (64 sets of four ways, 4 KiB
or 16 KiB pages, least-recently-used replacement); Config4 resets to
0xE0FCC126. Duplicate or misplaced TLB writes raise Machine Check. CFCR bits
2 and 1 disable the FTLB and Machine Check. WAIT wakes on a pending
interrupt with Status.IE clear.

The X2000 manufacturer documentation gives 32 KiB L1 instruction and data
caches, 8 ways, 32-byte lines; Config1 reports that geometry (128 sets).
Config2 reports 0x8000235F, the value read on the device: L2 SS=3 (512
sets), SL=5 (64-byte lines), SA=15 (16 ways per the Ingenic SDK flush code),
512 KiB. Writes to Config2 are ignored.

No cache contents are modeled. CPUs and DMA masters see coherent RAM, so
missing cache maintenance does not fail in the emulator, except on the
fixture page below. There are no dirty lines, so their loss or retention
across reset and power loss is not modeled. Cache, TLB and instruction
timing and contention between the two logical CPUs are not modeled. The CPU
clock is fixed at 1200 MHz; CPCCR changes do not change throughput.

``-M q2,dma-cache-fixture=clean`` serves data accesses to the 4 KiB page at
KSEG0 0x87F00000 from write-through 32-byte line snapshots shared by both
CPUs; Hit Invalidate D drops a line. ``late-refill`` keeps one stale line
through its first invalidation. KSEG1, instruction fetch and DMA see RAM.

The XBurst0 runs little-endian MIPS32r2 code from 0xF4000000, a local alias
of the 32 KiB SRAM at 0x13422000, with its interrupt vector at 0xF4000100.
It stays in reset, with its PDMA clock gated (CLKGR0 bit 21), until software
clears ``DMCS.SW_RST``, and addresses the first 512 MiB of physical space.
CPM SFTINT (INTC source 33, unmasked in DMR1) signals it; it replies through
DMNMB and DMINT on INTC source 5. Its 240 MHz clock is a functional value.
PDMA channel transfers and the secure ROM are not modeled.

SPI NAND
--------

The default flash is a Dosilicon DS35Q2GA: ID E5h 72h, 2048 blocks of 64
pages of 2048 + 64 bytes (256 MiB), two planes. The Q2 reads ID E5h 71h, a
DS35Q1GA: 1024 blocks of 64 x (2048 + 64)-byte pages (128 MiB), one plane.
The default does not match the device. ``nand-ds35q1ga=on`` presents ID 71h,
1024 blocks and that part's ECC-on read time. Block-protection ranges are
fractions of the selected part's block count. In both modes planes are
addressed by block number only; the plane-select column bit is ignored.

``-drive if=mtd,format=raw`` holds each page followed by its 64 spare
bytes. Power-on locks all blocks, enables ECC and loads page 0. Operations
complete on the virtual clock. Reads take 25 us with ECC off and 90 us with
ECC on (70 us for the DS35Q1GA), the maxima in table 4.6 of the DS35X2GAXXX
Rev.09 and DS35Q1GA-IB datasheets. Program (300 us, 320 us with ECC), block
erase (2 ms) and reset (5, 10 or 500 us from idle, program or erase) use
the DS35X2GAXXX typical values and limits. Only Get Feature and Reset are
accepted while busy. Programming ANDs data into the page. ECC parity, wear,
OTP and parameter-page contents, WP# and SPI bus timing are not modeled.
Flash state persists across SoC reset, on the assumption that the flash
stays powered.

Missing devices
---------------

- RTL8733BS Wi-Fi on MSC1 (QEMU has no SDIO card model) and its Bluetooth
  HCI peer on UART0; only the enable pins and energy scenarios exist.
- DPU composition other than unscaled layer 0 RGB888/ARGB8888 at the origin;
  per-scanline DMA, writeback, SRDMA. Pixels are sampled at frame end.
- Audio capture, PCM/TDM modes, DAC analog output; USB host mode and PHY
  electrical behavior; watchdog pretimeout interrupt; RTC calibration and
  hibernate wake; SADC latency; PLL and DSI link timing; rotator; DVFS.

``-d unimp`` lists accesses to the remaining APB, core and AHB space.

Boot options
------------

``-kernel`` loads a U-Boot legacy image (the stock ``xImage`` or a mainline
uImage) and starts CPU0 at its entry in the state the vendor boot loader
leaves: a0 = argc, a1 = argv, UART3 enabled with a non-zero LCR, boot marker
55h AAh 55h 00h at 0x12401005 and the SPL clock handoff (APLL 1200 MHz,
MPLL 1500, EPLL 300; CPU 1200, L2 600, AHB0 and AHB2 300, PCLK 150). CPU1
waits for the CCU. Without ``-append`` the command line is::

    console=ttyS3,115200n8 mem=128M@0x0 rootfstype=squashfs
    root=/dev/mtdblock_bbt_ro2 ro rootwait

``-M q2,boot-source=nand`` without ``-kernel`` copies the SPL from NAND
offset 0 (length from the ``INGE`` header at 0x104) to 0x12401000 and starts
CPU0 at 0xB2401800; the SPL programs clocks and DDR.

The first ``-serial`` is UART3 (console), the second UART0. ``-nic`` plugs
the USB cable at start: a host inside QEMU enumerates the guest's RNDIS
gadget and passes its Ethernet frames to the backend. ``-drive
if=sd,index=0`` is the microSD card on MSC2.

Machine options
---------------

===========================================  ==============================================
Property                                     Effect
===========================================  ==============================================
``boot-source=kernel|nand``                  Direct kernel boot (default) or SPL boot from NAND
``nand-ds35q1ga=on``                         Present the DS35Q1GA
``nand-ds35q1ga-ecc-read-us=N``              Its ECC-on read time, 25-70 us
``audio-wav=FILE``                           Write audio DMA channel 0 to a WAV file, and with observation times to a new ``FILE.pcm``; a format change stops the WAV
``power-trace=FILE``                         Write ``seconds component state mA`` per state change to a new FILE
``power-model=FILE``                         Override energy parameters with ``name value`` lines (``#`` comments)
``dma-cache-fixture=off|clean|late-refill``  Cache visibility page (see CPU and caches)
``xburst0-wait-irq-insns=N``                 On wake from WAIT, run up to N (0-8) XBurst0 instructions before the interrupt
``usb-host-fixture=on``                      Replace the device-mode controller with QEMU's DWC2 host, for tests; ``usb-host-legacy-fixture=on`` keeps its upstream eight-channel, unclocked setup
===========================================  ==============================================

Machine control
---------------

A chardev with id ``q2ctl`` (for example ``-chardev
socket,id=q2ctl,path=ctl.sock,server=on,wait=off``) takes one command per
line and answers ``ok ...`` or ``error: ...``.

=============================================  ==============================================
Command                                        Effect
=============================================  ==============================================
``key power|up|down|prev|next down|up``        Press or release a button
``wheel POS|up``, ``wheel spin FROM TO MS``    Touch at 1-200 or release; slide over MS ms
``touchscreen down [X Y]``, ``... up``         Contact at X 0-319, Y 0-374, release
``jack 3.5|4.4 in|out``, ``usb in|out``        Jack detect; USB cable and VBUS
``battery MV PCT``, ``battery model``          Fix both gauges, or follow the model
``adc CHANNEL VALUE``                          SADC input code, 0-1023
``power``, ``power-json``                      Energy and residency per component, CPU wakeups
``radio [wifi MODE|bt MODE]``                  Radio scenario and frame counters
``profile [reset]``                            1 ms CPU samples per thread (stock kernel only)
``audio``, ``dac``, ``dpu``, ``dsi``, ``usb``  Audio DMA, codec, display, panel, RNDIS state
``ccu``, ``gpio``, ``ddr``, ``wifi``           IRQ routing, Port Z interleaving, DDR, radio pins
``pwm N``, ``pwm-state N``, ``clock-json``     PWM duty and phases, CPM clocks
``audio-capture-reset``                        Truncate the capture files while audio is idle
=============================================  ==============================================

Fault controls
--------------

Faults are host-side fixture state, survive SPI and SoC reset, and reach
the guest only as normal status bits. NAND indices are physical.

===============================================  ==============================================
Command                                          Effect
===============================================  ==============================================
``nand ecc PAGE clean|corrected|uncorrectable``  Reads report ECC status 01b with intact data, or 10b with five bits of byte 0 flipped; with ECC disabled, ``corrected`` flips one bit
``nand program PAGE on|off``                     Fail programs with P_FAIL, media unchanged
``nand erase BLOCK on|off``                      Fail erases with E_FAIL, media unchanged
``nand bad BLOCK``                               Write 00h to the first spare byte of the block's pages 0 and 1
``nand cut BYTES``                               During a program or erase, commit the first BYTES (0-2112 or 0-135168), then reset flash and SoC; the prefix is not the chip's programming order
``nand clear``, ``nand info``                    Remove fault settings (bad-block markers stay); report ID and geometry
``sd fault TYPE once|on``, ``sd clear``          Fail MSC2 reads and writes with SDHCI ``command-timeout``, ``data-crc`` or ``data-timeout``; failed writes leave the image unchanged
===============================================  ==============================================

Energy model
------------

Each device model reports a state with a battery current I_c. Between
state changes, with V the terminal voltage::

    I     = sum of I_c
    E_c  += I_c * integral(V dt)                    (mJ for mA, V, s)
    SOC  -= I * dt / (3600 * capacity)
    V1   += (I * R1 - V1) * (1 - exp(-dt / (R1 * C1)))
    V     = OCV(SOC) - I * R0 - V1

OCV(SOC) is interpolated from a typical Li-ion curve, not measured on the
Q2 cell (3.30 V at 0 %, 3.84 V at 50 %, 4.18 V at 100 %). The battery
advances at each state change and every second, when V and SOC are written
to the AXP2101 and CW2015. The backlight draws duty x ``backlight_full_ma``.
Each frame adds a refresh pulse, and changed pixels an update pulse, of
min(frame period, 1 ms). In the ``lps``, ``cam`` and pin-enabled Wi-Fi
states each RNDIS frame occupies 8 x bytes / ``wifi_payload_mbps`` us of TX
or RX airtime.

======================================  ================  ===================================
Parameter                               Default           Provenance
======================================  ================  ===================================
``base_ma``                             78 mA             Whole-board current measured on the device at the USB input
``cpu_active_ma``, ``cpu_wait_ma``      49, 0 mA          7.4 mV battery sag with one core busy, measured, over the assumed R0; CPU1 offline changed nothing measurable
``panel_ma``, ``panel_blank_ma``        18, 1 mA          74 mW display path difference, measured; split assumed
``audio_ma``, ``dac_digital_ma``        3, 1.7 mA         18 mW digital stream path at 3.9 V, measured; split assumed
``dac_ma``, ``dac_held_ma``             31, 29 mA         133 mW stream path and 114 mW analog hold, measured
``wifi_enabled_ma``                     5 mA              20 mW radio-on contrast near 4 V, measured
``display_scanout_ma``, ``..._update``  25, 10 mA         Assumed
``backlight_full_ma``                   30 mA             Assumed, linear in duty
``sd_ma``, ``nand_ma``                  35, 20 mA         Assumed; idle 0.5 and 0.05 mA
``wheel_*``, ``touchscreen_*``          0-2 mA            Assumed
``wifi_{ips,lps,cam,tx,rx}_ma``         0.2-230 mA        Assumed (0.2, 2, 45, 230, 65); ``wifi_payload_mbps`` 24
``bt_{idle,scan,connect,a2dp}_ma``      2-15 mA           Assumed (2, 12, 10, 15); ``bt_uart_tx_ma`` 1
``capacity_mah``                        1100 mAh          Assumed; ``soc_start`` 0.80
``r0_ohm``, ``r1_ohm``, ``c1_f``        0.15, 0.05, 1200  Assumed (tau = 60 s)
======================================  ================  ===================================

The measured values are USB-input contrasts used as battery-side estimates.
``cpu_active_ma`` depends on ``r0_ohm``; change them together. SD and NAND
per-operation currents default to ``sd_ma`` and ``nand_ma``.

``radio wifi auto|unmodeled|off|ips|lps|cam`` and ``radio bt
auto|unmodeled|off|idle|scan|connect|a2dp`` fix a radio state; ``auto``
follows the enable pins, where a driven-high pin charges ``wifi_enabled_ma``
or ``bt_idle_ma``. ``wifi_tail_ms``, ``wifi_tail_trigger_bytes`` and
``wifi_tail_window_ms`` add an awake tail after LPS traffic;
``wifi_lps_watchdog=1`` replays the RTL8733BS driver's 2 s LPS watchdog on
frames from ``radio wifi-frame tx|rx-unicast|rx-other BYTES``. UART0
transmit time charges ``bt_uart_tx_ma``.

The model omits voltage, temperature and ageing effects on the loads, CPU
frequency, cache and DDR traffic, deep-sleep leakage, RF behavior and card
firmware activity. Its energy compares workloads on the same emulator and
parameters; it does not predict physical battery runtime.
