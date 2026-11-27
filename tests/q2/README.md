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

The binaries link against the build container's libraries, so run the
qtest controls in the same container. The energy controls read the
model's cumulative counters through `energy_window.py`, which checks that
every residency covers the window exactly. The watchdog control needs the
synthetic uImage.

```sh
podman run --rm --network none --security-opt label=disable \
    -v "$PWD:/w" -w /w q2-qemu-build sh -ec '
    qemu=build/qemu-x2000/qemu-build/qemu-system-mipsel
    python3 tests/q2/make-qtest-uimage.py build/qtest-fixture.uImage
    for test in cpu-rate-energy headphone-phase-energy storage-audio-energy \
                radio-energy display-energy; do
        python3 tests/q2/$test.py --binary "$qemu" --out "build/q2-$test"
    done
    python3 tests/q2/watchdog.py --qemu "$qemu" \
        --kernel build/qtest-fixture.uImage --out build/q2-watchdog
'
```

Output directories must be fresh, and short enough for Unix socket
paths. The TCP_CONGESTION socket ABI control compiles its fixture for the
host and for MIPS in the container and runs it under `qemu-mipsel`.
`--baseline` adds an emulator without the fix as the negative control.

```sh
python3 tests/q2/tcp-congestion.py --out build/q2-tcp-congestion
```

For the historical OS profile, build the compatibility branch with QEMU's
standard configuration for `mipsel-softmmu`. Run that branch's display and
watchdog controls with explicit binary, image and fresh output paths.

```sh
python3 tests/q2/dpu.py --qemu "$qemu" --kernel "$image" --out "$dpu_output"
python3 tests/q2/watchdog.py --qemu "$qemu" --kernel "$image" --out "$watchdog_output"
```
