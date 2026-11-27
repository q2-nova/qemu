# Shanling Q2 emulation

The `q2` branch adds the XBurst CPUs, X2000 peripherals and Shanling Q2
machine to QEMU v10.1.0. The delivered targets are
`qemu-system-mipsel` for the Q2 board and `qemu-mipsel` for MIPS user-mode
profiling. The historical OS compatibility machine lives on
`q2-os-compat`.

## Build

Run `sh tests/q2/build.sh` from the fork. It needs Podman and network
access for the build environment and QEMU's pinned dependency downloads.
The binaries are written to `build/qemu-x2000/qemu-build/`.
QEMU's standard configure and Ninja commands are also supported.
See [QEMU build documentation](../../docs/devel/build-system.rst).

## Check

The host-only device test compiles the real descriptor engine and
uses generated buffers. It needs Python 3 and Clang with ASan and UBSan.

```sh
python3 tests/q2/test_usb_ddma.py
```

For a CPU regression, build the system emulator, then run the TLB test.
It compiles its own synthetic MIPS guest in the build container.

```sh
python3 tests/q2/ftlb.py
```

Many peripheral tests run QEMU with qtest acceleration and accept a
`--kernel` uImage and a QEMU binary. Check each test's `--help` for
arguments. The synthetic uImage generator creates a four-byte MIPS NOP
for paused tests that only need an image accepted by the board loader.

```sh
mkdir -p build
python3 tests/q2/make-qtest-uimage.py build/qtest-fixture.uImage
```

For the historical OS profile, build the compatibility branch with QEMU's
standard configuration for `mipsel-softmmu`. Run that branch's display and
watchdog controls with explicit binary, image and fresh output paths.

```sh
python3 tests/q2/dpu.py --qemu "$qemu" --kernel "$image" --out "$dpu_output"
python3 tests/q2/watchdog.py --qemu "$qemu" --kernel "$image" --out "$watchdog_output"
```
