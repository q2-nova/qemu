#!/bin/sh
set -eu

if [ "$#" -ne 1 ]; then
    echo "usage: $0 fresh-output-directory" >&2
    exit 2
fi

source_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
out=$1
cc=${CROSS_COMPILE:-mipsel-linux-gnu-}gcc
objcopy=${CROSS_COMPILE:-mipsel-linux-gnu-}objcopy
mkdir "$out"

"$cc" -Os -Wall -Wextra -Werror -ffreestanding -mips32r2 -msoft-float \
    -G0 -mno-abicalls -fno-pic -fno-pie -no-pie -nostdlib -static \
    -Wl,-T,"$source_dir/firmware.ld",--build-id=none \
    "$source_dir/entry.S" "$source_dir/firmware.c" -o "$out/firmware.elf"
"$objcopy" -O binary -j .image "$out/firmware.elf" "$out/firmware.bin"

cat > "$out/embedded.S" <<ASM
    .section .rodata
    .balign 4
    .globl firmware_start, firmware_end
firmware_start:
    .incbin "$out/firmware.bin"
firmware_end:
    .section .note.GNU-stack,"",@progbits
ASM
"$cc" -Os -Wall -Wextra -Werror -mips32r2 -static -pthread \
    "$source_dir/probe.c" "$out/embedded.S" -o "$out/xburst0-probe"
sha256sum "$out/firmware.bin" "$out/xburst0-probe" > "$out/artifacts.sha256"
