#!/bin/sh
# Build from this committed fork checkout. No downstream patch replay.
set -eu
cd "$(dirname "$0")/../.."
root=$PWD
out=build/qemu-x2000/qemu-build
targets=mipsel-softmmu,mipsel-linux-user

podman image exists q2-qemu-build ||
    podman build -t q2-qemu-build -f tests/q2/Containerfile tests/q2
mkdir -p "$out"
podman run --rm --security-opt label=disable -v "$root:/w" -w "/w/$out" \
    q2-qemu-build sh -ec '
    if [ ! -f build.ninja ]; then
        /w/configure --target-list="$1" --disable-docs --disable-werror \
            --enable-slirp --enable-fdt=system --disable-gtk --disable-sdl \
            --disable-vnc --disable-opengl
    fi
    ninja -j2 qemu-system-mipsel qemu-mipsel
' sh "$targets"
