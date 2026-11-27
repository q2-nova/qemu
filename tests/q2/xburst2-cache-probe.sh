#!/bin/sh
# Execute the installed kernel's cache diagnostic on its private scratch page.
set -eu
test "$(cat /sys/devices/system/cpu/online)" = "0-1"
printf 'kernel_notes_sha256=%s\n' "$(sha256sum /sys/kernel/notes | cut -d' ' -f1)"
printf 'online=0-1\n'
for field in order shared refresh; do
    printf 'dma_cache_%s=' "$field"
    cat "/sys/module/dma_cache/parameters/$field"
done
debug=/sys/kernel/debug
owned=
mounted=
cleanup() {
    if [ "$mounted" = yes ]; then umount "$owned" || return 1; fi
    if [ -n "$owned" ]; then rmdir "$owned" || return 1; fi
}
if [ ! -r "$debug/x2000_dma/probe" ]; then
    owned="$(mktemp -d /tmp/q2-cache-probe.XXXXXX)"
    trap 'cleanup' EXIT
    trap 'exit 1' HUP INT TERM
    mount -t debugfs -o ro,nosuid,nodev,noexec debugfs "$owned"
    mounted=yes
    debug="$owned"
fi
cat "$debug/x2000_dma/probe"
cleanup
trap - EXIT HUP INT TERM
echo cache_probe_complete=1
