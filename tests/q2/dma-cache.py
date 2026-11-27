#!/usr/bin/env python3
"""Run XBurst2 loads and cache ops against SFC and MSC2 DMA in the Q2 model."""
import argparse
from contextlib import ExitStack
import fcntl
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]

SOURCE = Path(__file__).with_suffix('.S')
OLD = bytes.fromhex('44332211') * 24
NAND_PAYLOAD = bytes((37 * index + 11) & 0xff for index in range(128))
SD_SECTORS = tuple(bytes((41 * index + 53 * sector + 17) & 0xff
                         for index in range(512)) for sector in range(2))
RESULT_PHYS = 0x8000
DMA_PHYS = 0x07f00100


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def word(data, offset):
    return int.from_bytes(data[offset:offset + 4], 'little')


def connect(directory, name, stack, process):
    sock = stack.enter_context(socket.socket(socket.AF_UNIX))
    sock.settimeout(4)
    end = time.monotonic() + 8
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        while process.poll() is None and time.monotonic() < end:
            try:
                sock.connect(f'/proc/self/fd/{fd}/{name}')
                return stack.enter_context(sock.makefile('rwb', buffering=0))
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(.02)
    finally:
        os.close(fd)
    raise RuntimeError(f'QEMU socket {name} did not start; see {directory}/qemu.log')


def read_phys(qtest, address, length):
    qtest.write(f'read {address:#x} {length}\n'.encode())
    status, _, payload = qtest.readline().decode().strip().partition(' ')
    if status != 'OK' or not payload.startswith('0x'):
        raise ValueError(f'qtest read {address:#x}: {status} {payload}')
    data = bytes.fromhex(payload[2:])
    if len(data) != length:
        raise ValueError(f'qtest read {address:#x}: returned {len(data)} bytes')
    return data


def qmp(qm, command):
    qm.write((json.dumps({'execute': command}) + '\n').encode())
    while True:
        message = json.loads(qm.readline())
        if 'event' in message:
            continue
        if 'return' not in message:
            raise ValueError(message)
        return message['return']


def verify(producer, mode, data, physical, record):
    result = struct.unpack_from('<19I', data)
    if producer == 'msc2':
        first = OLD[:4] + SD_SECTORS[0][:64] + OLD[68:]
        second = OLD[:4] + SD_SECTORS[1][:64] + OLD[68:]
    else:
        first = OLD[:1] + NAND_PAYLOAD[:64] + OLD[65:]
        second = OLD[:1] + NAND_PAYLOAD[64:] + OLD[65:]
    stale = mode != 'default'
    replay = mode == 'late-refill'
    observations = {
        'in_flight_head': (1, word(OLD, 4)),
        'in_flight_middle': (2, word(OLD, 36)),
        'cpu0_cached_after_dma': (4, word(OLD if stale else first, 4)),
        'cpu0_uncached_after_dma': (5, word(first, 4)),
        'cpu0_unprimed_tail_after_dma': (6, word(first, 64)),
        'cpu0_after_l2_only_invalidate': (7, word(OLD if stale else first, 4)),
        'cpu0_k0_uncached': (8, word(first, 4)),
        'cpu0_k0_cached_again': (9, word(OLD if stale else first, 4)),
        'cpu1_cached_after_dma': (10, word(OLD if stale else first, 4)),
        'cpu1_uncached_after_dma': (11, word(first, 4)),
        'cpu1_done': (12, 1),
        'cpu0_after_ordered_maintenance': (13, word(OLD if replay else first, 4)),
        'cpu0_middle_after_l1_hit_invalidate': (14, word(first, 36)),
        'cpu0_uncached_after_maintenance': (15, word(first, 4)),
        'cpu0_cached_after_second_dma': (16, word(first if stale else second, 4)),
        'cpu0_cached_after_second_maintenance': (17, word(second, 4)),
        'cpu0_uncached_after_second_maintenance': (18, word(second, 4)),
    }
    record['words'] = {name: f'{result[index]:08x}'
                       for name, (index, _) in observations.items()}
    record['in_flight_status'] = f'{result[3]:08x}'
    completion_or_error = 0x8002 if producer == 'msc2' else 0x13
    if result[3] & completion_or_error:
        raise ValueError(f'{mode}: DMA already complete or failed at the in-flight load')
    record['cached_after_refresh_hex'] = data[96:].hex()
    record['backing_after_second_dma_hex'] = physical.hex()
    for name, (index, expected) in observations.items():
        if result[index] != expected:
            raise ValueError(f'{mode} {name}: {result[index]:#x} != {expected:#x}')
    if data[96:] != first or physical != second:
        raise ValueError(f'{mode}: a DMA/refresh byte or an adjacent sentinel differed')


def run_case(binary, out, image, producer, mode, record):
    directory = out / producer / mode
    directory.mkdir()
    name = 'q2-dma-cache-' + uuid.uuid4().hex
    machine = 'q2' if mode == 'default' else f'q2,dma-cache-fixture={mode}'
    command = [
        'podman', 'run', '--rm', '--name', name,
        '--network', 'none', '--security-opt', 'label=disable',
        '-v', f'{ROOT}:/w:ro', '-v', f'{out}:/fixture:ro',
        '-v', f'{directory}:/out', image, '/w/' + str(binary.relative_to(ROOT)),
        '-M', machine, '-accel', 'tcg,thread=single', '-icount', 'shift=3,sleep=on',
        '-S', '-kernel', f'/fixture/{producer}.uImage', '-nic', 'none',
        '-display', 'none', '-serial', 'null', '-monitor', 'none',
        '-qtest', 'unix:/out/qt,server=on,wait=off',
        '-qmp', 'unix:/out/qm,server=on,wait=off',
    ]
    if producer == 'msc2':
        # SD card realization requires a writable backend. Snapshot protects
        # the generated card's read-only base and no guest command writes it.
        command += ['-drive', 'if=sd,index=0,format=raw,file=/fixture/msc2.img,snapshot=on']
    else:
        command += ['-drive', 'if=mtd,format=raw,file=/fixture/sfc.img,readonly=on']
    record['command'] = command
    record['rounds'] = []
    with (directory / 'qemu.log').open('x') as log, ExitStack() as stack:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            qt = connect(directory, 'qt', stack, process)
            qm = connect(directory, 'qm', stack, process)
            json.loads(qm.readline())
            qmp(qm, 'qmp_capabilities')
            for attempt in range(2):
                if attempt:
                    qmp(qm, 'system_reset')
                qmp(qm, 'cont')
                end = time.monotonic() + 6
                while time.monotonic() < end:
                    if word(read_phys(qt, RESULT_PHYS, 4), 0) == 0x43414348:
                        break
                    time.sleep(.005)
                else:
                    raise TimeoutError(f'{mode}: Q2 did not finish SFC/CPU1 probe')
                qmp(qm, 'stop')
                data = read_phys(qt, RESULT_PHYS, 192)
                physical = read_phys(qt, DMA_PHYS, 96)
                round_record = {'reset': bool(attempt)}
                record['rounds'].append(round_record)
                verify(producer, mode, data, physical, round_record)
                if producer == 'msc2':
                    tail = read_phys(qt, 0x07f00800, 448)
                    if tail != SD_SECTORS[1][64:]:
                        raise ValueError('MSC2 second ADMA descriptor did not write the sector tail')
                    round_record['msc2_tail_sha256'] = hashlib.sha256(tail).hexdigest()
                if not attempt:
                    # Reset retains RAM. Clear the result block before the next
                    # boot so a stopped or stuck CPU cannot reuse these results.
                    qt.write(f'writel {RESULT_PHYS:#x} 0\n'.encode())
                    if qt.readline().strip() != b'OK':
                        raise RuntimeError('qtest could not clear the result marker')
            qmp(qm, 'quit')
            record['exit_status'] = process.wait(timeout=8)
            if record['exit_status']:
                raise RuntimeError(f'QEMU exited unsuccessfully; see {log.name}')
        finally:
            if process.poll() is None:
                cleanup = subprocess.run(['podman', 'stop', '--time', '1', name],
                                         capture_output=True, timeout=12)
                record['cleanup_exit_status'] = cleanup.returncode
                record['exit_status'] = process.wait(timeout=8)
    record['qemu_log_sha256'] = digest(directory / 'qemu.log')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    binary, out = args.qemu.resolve(), args.out.resolve()
    if (not binary.is_relative_to(ROOT / 'build') or
            not out.is_relative_to(ROOT / 'build')):
        parser.error('QEMU and output must be under the worktree build directory')
    with (ROOT / 'build/emulator-benchmark.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX)
        run(binary, out)


def run(binary, out):
    out.mkdir(parents=True, exist_ok=False)

    report = {'passed': False, 'hardware': False, 'qemu_sha256': digest(binary),
              'fixture_source_sha256': digest(SOURCE),
              'runner_sha256': digest(Path(__file__)), 'cases': {}}
    try:
        image = subprocess.check_output(['podman', 'image', 'inspect', '--format',
                                         '{{.Id}}', 'q2-qemu-build'],
                                        text=True, timeout=8).strip()
        report['compiler_image'] = image
        command = ['podman', 'run', '--rm', '--network', 'none',
                   '--security-opt', 'label=disable', '-v', f'{ROOT}:/w:ro',
                   '-v', f'{out}:/out', '-w', '/out', image, 'sh', '-ec', '''
for producer in sfc msc2; do
    defines=
    if [ "$producer" = msc2 ]; then
        defines=-DMSC2
    fi
    mipsel-linux-gnu-gcc -nostdlib -static -mips32r5 -msoft-float -mno-abicalls \
        -fno-pic -no-pie -Wl,-Ttext,0x80100000,-e,_start,--build-id=none \
        $defines -o "$producer.elf" /w/tests/q2/dma-cache.S
    mipsel-linux-gnu-objcopy -O binary -j .text "$producer.elf" "$producer.bin"
    SOURCE_DATE_EPOCH=1 mkimage -A mips -O linux -T kernel -C none \
        -a 0x80100000 -e 0x80100000 -n 'Q2 DMA cache probe' \
        -d "$producer.bin" "$producer.uImage"
done
''']
        report['compiler_command'] = command
        with (out / 'build.log').open('x') as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                           check=True, timeout=45)
        report['compiler_log_sha256'] = digest(out / 'build.log')
        with (out / 'sfc.img').open('xb') as stream:
            # Four block-backend sectors cover the NAND data used here.
            stream.write(NAND_PAYLOAD.ljust(2048, b'\xff'))
        with (out / 'msc2.img').open('xb') as stream:
            stream.write(b''.join(SD_SECTORS))
            stream.truncate(1 << 20)
        for producer in ('sfc', 'msc2'):
            (out / producer).mkdir()
            media = out / f'{producer}.img'
            fixture = out / f'{producer}.uImage'
            record = report['cases'][producer] = {'media_sha256': digest(media),
                                               'kernel_sha256': digest(fixture),
                                               'modes': {}}
            for mode in ('default', 'clean', 'late-refill'):
                case = record['modes'][mode] = {}
                run_case(binary, out, image, producer, mode, case)
            if record['media_sha256'] != digest(media):
                raise ValueError(f'{producer} image changed during the run')
        if report['qemu_sha256'] != digest(binary):
            raise ValueError('QEMU executable changed during the run')
        report['passed'] = True
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        with (out / 'result.json').open('x') as receipt:
            json.dump(report, receipt, indent=2)
            receipt.write('\n')
        print(out / 'result.json')


if __name__ == '__main__':
    main()
