"""Run energy controls against one isolated Q2 machine with a virtual clock."""
import hashlib
import json
from pathlib import Path
import socket
import struct
import subprocess
import time
import zlib


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def boot_fixture(path, payload=bytes(4)):
    header = struct.pack(
        '>7I4B32s', 0x27051956, 0, 0, len(payload), 0x80010000, 0x80010000,
        zlib.crc32(payload), 5, 5, 2, 0, b'energy qtest fixture',
    )
    path.write_bytes(header[:4] + struct.pack('>I', zlib.crc32(header))
                     + header[8:] + payload)


def attach(process, name):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f'QEMU exited with status {process.returncode}')
        with socket.socket(socket.AF_UNIX) as conn:
            try:
                conn.connect(str(name))
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(.02)
                continue
            conn.settimeout(5)
            return conn.makefile('rwb', buffering=0)
    raise TimeoutError(name)


def run(binary, out, test, workload, *, machine='q2', nic='none', extra=(), inputs=(), direct_kernel=True):
    binary = binary.resolve(strict=True)
    kernel = out / 'fixture.uImage'
    kernel_args = []
    if direct_kernel:
        boot_fixture(kernel)
        kernel_args = ['-kernel', kernel.name]
    command = [str(binary), '-M', machine, '-accel', 'qtest', *kernel_args,
               '-display', 'none', '-nic', nic, '-serial', 'null', '-serial', 'null',
               '-monitor', 'none', '-qtest', 'unix:q.sock,server=on,wait=off',
               '-chardev', 'socket,id=q2ctl,path=c.sock,server=on,wait=off', *extra]
    receipt = dict(passed=False, hardware=False, cpu_execution=False, command=command,
                   kernel_sha256=digest(kernel) if direct_kernel else None, binary_sha256=digest(binary),
                   test_sha256=digest(Path(test)), runner_sha256=digest(Path(__file__)),
                   fixture_sha256={p.name: digest(p) for p in inputs}, checks=[])
    try:
        with (out / 'qemu.log').open('xb') as log, subprocess.Popen(
            command, cwd=out, stdout=log, stderr=subprocess.STDOUT,
        ) as process:
            try:
                with attach(process, out / 'q.sock') as qt, attach(process, out / 'c.sock') as ctl:
                    receipt.update(workload(qt, ctl, receipt['checks']) or {})
                    receipt['passed'] = True
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=5)
    except BaseException as exc:
        receipt.update(passed=False, error=repr(exc))
        raise
    finally:
        if (out / 'qemu.log').is_file():
            receipt['log_sha256'] = digest(out / 'qemu.log')
        with (out / 'result.json').open('x') as stream:
            json.dump(receipt, stream, indent=2)
            stream.write('\n')
        print(out / 'result.json')
