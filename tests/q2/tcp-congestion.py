#!/usr/bin/env python3
"""Run the TCP_CONGESTION socket ABI fixture natively and under qemu-mipsel.

Compiles tests/q2/tcp-congestion.c for the host and as a static MIPS
binary in the build container, then runs both there. The sockets are
never connected, so no network is used. With --baseline, an emulator
without the fix must reproduce the truncated initial congestion name.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'tests/q2/tcp-congestion.c'
PASS = b'TCP_CONGESTION_RESULT 28 0\n'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=ROOT / 'build/qemu-x2000/qemu-build/qemu-mipsel',
                        help='qemu-mipsel under test (default: the tests/q2/build.sh output)')
    parser.add_argument('--baseline', type=Path, help='optional qemu-mipsel without the fix')
    parser.add_argument('--out', type=Path, required=True, help='fresh output directory')
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    emulators = {'candidate': args.qemu.resolve(strict=True)}
    if args.baseline:
        emulators['baseline'] = args.baseline.resolve(strict=True)
    mounts = ['-v', f'{ROOT}:/w:ro', '-v', f'{out}:/o']
    for name, path in emulators.items():
        mounts += ['-v', f'{path}:/e/{name}:ro']
    prefix = ['podman', 'run', '--rm', '--network', 'none', '--security-opt', 'label=disable',
              *mounts, '-w', '/o', 'q2-qemu-build']
    record = dict(passed=False, hardware=False, source_sha256=sha(SOURCE), runner_sha256=sha(__file__),
                  emulators={name: sha(path) for name, path in emulators.items()}, runs=[])

    def save():
        (out / 'result.json').write_text(json.dumps(record, indent=2) + '\n')

    def run(name, command, expected=0, output=b''):
        reply = subprocess.run(prefix + command, capture_output=True, timeout=120)
        (out / f'{name}.stdout').write_bytes(reply.stdout)
        (out / f'{name}.stderr').write_bytes(reply.stderr)
        row = dict(name=name, command=command, expected_exit=expected, exit_status=reply.returncode,
                   passed=reply.returncode == expected and reply.stdout == output and not reply.stderr)
        record['runs'].append(row)
        save()
        if not row['passed']:
            raise SystemExit(f'{name} failed: exit {reply.returncode}, see {out}')

    flags = ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror']
    try:
        run('native-compile', ['gcc', *flags, '/w/tests/q2/tcp-congestion.c', '-o', 'native'])
        run('target-compile', ['mipsel-linux-gnu-gcc', *flags, '-static', '-D_FILE_OFFSET_BITS=64',
                               '-D_TIME_BITS=64', '/w/tests/q2/tcp-congestion.c', '-o', 'target'])
        record['binaries'] = {name: sha(out / name) for name in ('native', 'target')}
        run('native', ['./native'], output=PASS)
        run('candidate', ['/e/candidate', './target'], output=PASS)
        if 'baseline' in emulators:
            run('baseline', ['/e/baseline', './target'], 23, b'TCP_CONGESTION_FAIL 1\n')
        record['passed'] = True
    finally:
        save()
    print(json.dumps(dict(passed=record['passed'], runs=len(record['runs']))))


if __name__ == '__main__':
    main()
