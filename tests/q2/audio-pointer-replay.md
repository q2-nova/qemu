# Captured DMA/FIFO read-view regression

`audio-pointer-replay.py` exercises one synthetic read view with the Q2 qtest
accelerator. CPUs do not execute the loaded kernel. The image is only a board
initialization prerequisite. The command refuses even a stopped TCG machine
with a qtest transport attached.

The fixed channel-zero transcript returns DMA-base+14304 before and after FIFO
reads of60,64,56 bytes. These values reproduce the captured inconsistent
consumption pair, then a coherent catch-up. This does not assert why physical
DBA/FIFO observations disagreed. DMA data, FIFO contents, clocks and default
model timing are not changed. When replay is idle, the existing read/tick path
is retained. Any MMIO write aborts a partial transcript; an unexpected register
or read width records a mismatch and aborts. Completion does not automatically
re-arm. Explicit clear retains lifetime completion/abortion counters.

Control commands, available only under `-accel qtest`:

- `audio-pointer-replay observed-fifo-regression BASE`: admit an aligned32-bit
  generated DMA base only while channels are idle and replay is cleared.
- `audio-pointer-replay status`: numeric state, progress and lifetime counts.
- `audio-pointer-replay clear`: retire any partial transcript and clear its phase.

The test records the actual model MMIO values, then passes those same bytes to
native compilations of the old and corrected kernel `x2000_position`, prepare,
and generic ALSA wrap calculation extracted by the maintained
`test_audio_pointer_monotonic.py` source-pinned control. It does not independently
invent another sequence for the C regression. Old code returns14244→14240 and
ALSA127040; corrected code returns14244→14244→14248 and keeps ALSA109401 for the
incoherent pair. No live-kernel execution, analog or hardware qualification is
claimed.

Run with explicit fresh paths and the common emulator lock (the script owns it):

```sh
python3 tests/q2/audio-pointer-replay.py \
  --binary build/EXACT-EMULATOR/qemu-build/qemu-system-mipsel \
  --kernel build/EXACT-IMAGE/xImage \
  --kernel-control tests/perf/test_audio_pointer_monotonic.py \
  --out build/FRESH-REPLAY
```

Initial local replay01 retained a test setup failure: it enabled the FIFO flag
without routing/format enable, so the existing `ch_enabled` predicate correctly
remained false. Replay02 fixes only that negative fixture setup. Model output
and the kernel fixtures remain independently hash-bound.
