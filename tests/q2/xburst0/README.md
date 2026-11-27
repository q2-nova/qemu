# XBurst0 mailbox fixture

Build the freestanding image and its static Linux loader with the configured
Buildroot SDK. Use a fresh output directory for each build.

```sh
: "${Q2_SDK:?set Q2_SDK to the Buildroot SDK directory}"
CROSS_COMPILE="$Q2_SDK/bin/mipsel-buildroot-linux-gnu-" \
    sh tests/q2/xburst0/build.sh build/xburst0-fixture-01
sha256sum -c build/xburst0-fixture-01/artifacts.sha256
```

The build produces an ELF for symbols, a raw firmware image and a Linux
executable that embeds the raw bytes. Stage the executable in a disposable
QEMU Linux guest with `/dev/mem`, both Linux CPUs online and no active MCU
owner. Run `xburst0-probe --run-owned` as root. This mode uses the raw
XBurst2 INTC source for IRQ 5 while Linux masks that IRQ on both CPU banks.
For Linux delivery, load the matching guest IRQ module and run
`xburst0-probe --linux-irq`. The module acknowledges the normal mailbox
pending bit, and the guest runner must establish that the module's IRQ
counter increments. Both modes require a successful exit, the
`XBURST0 cleanup=verified` line and the mode-specific `XBURST0 PASS` marker.

`--preflight` only reads registers with accessible clocks.
`--run-owned` and `--linux-irq` briefly enable the PDMA and INTC4 gates
before checking reset, security mode, IRQ masks and pending state. Use a disposable
guest with exclusive ownership of TCSM,
the MCU doorbells and these gate bits. Linux must stay awake throughout the
experiment. The loader verifies the original 32 KiB TCSM contents and
register values after returning the MCU to its initial held-reset state.
Normal success and bounded errors run the same cleanup, including SIGINT
or SIGTERM. A guest crash, SIGKILL or power loss can prevent cleanup.

## Firmware ABI and event order

- Reset and IRQ vectors are at local addresses `0xf4000000` and
  `0xf4000100`. Linux writes those bytes at physical `0x13422000`.
  The shared struct is at offset `0x4000` and the last TCSM word is a
  sentinel. The MCU uses the flat SoC bus addresses for CPM, PDMA and
  any LPDDR input.
- Linux writes payload bytes, publishes the sequence with a memory
  barrier, then asserts `CPM_SFTINT`. The MCU IRQ entry reads IntCtl/EPC,
  acknowledges CPM and publishes its IRQ count. Firmware computes
  32-bit FNV-1a over 23 bytes in a 64-byte ring, writes the checksum,
  tail sentinel and reply sequence, then writes the sequence to DMNMB.
- Sequence 1 starts in held reset, forces a request between the main
  loop's check and WAIT, and checks that masking at DMR1 prevents IRQ
  entry. After unmasking and releasing that checkpoint, the test checks
  that DMINT suppresses the Linux IRQ line while retaining mailbox
  pending, and that unmasking asserts the line until acknowledgment.
- Sequences 2–9 repeat across a sampled `DMCS.SLEEP` state with varied
  ring offsets. The IRQ entry skips an already-satisfied WAIT when
  interrupted in the final instruction window. Sequence 10 is held
  by an explicit firmware checkpoint so MCU reset can occur before
  reply publication. The test checks that reply 9 persists and that no
  mailbox becomes pending, then reloads the fixture and requires
  sequence 11 to succeed. A thread pinned to Linux CPU 1 records
  progress while the controller runs on CPU 0. Linux IRQ mode uses
  a single sequence with the installed handler enabled.

The fixture has an ABI field for a Linux-owned LPDDR buffer. Exercise requires
a suitable allocation supplied by Linux and its own receipt. The firmware
layout is based on the X2000 programming manual, sections 24 and 26.7,
and the vendor libbare `CORE_MCU` startup and interrupt dispatch.
