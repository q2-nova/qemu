#!/usr/bin/env python3
"""Execute the normal-mode XBurst0 reset/IRQ vectors inside the Q2 TCG machine."""
import argparse
from contextlib import ExitStack
import fcntl
import hashlib
import json
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import uuid
import zlib

ROOT = Path(__file__).resolve().parents[2]
import pcm_capture

TCSM = 0x13422000
STATE = TCSM + 0x7000
PDMA = 0x13421000
INTC = 0x10001000
CPM = 0x10000000
RTC = 0x10003000
UART1 = 0x10031000
UART1_INT = 1 << 14  # INTC4 source 46
AUDIO = 0x134d0000
CLKGR0 = CPM + 0x20
PDMA_GATE = 1 << 21
DMCS = PDMA + 0x30
DMNMB = PDMA + 0x34
DMINT = PDMA + 0x3c
SRC = Path(__file__).with_suffix('.S')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def parked_kernel():
    # MIPS Linux legacy uImage; CPU0 remains in WAIT throughout this probe.
    code = struct.pack('<III', 0x42000020, 0x1000fffe, 0)
    header = struct.pack('>7I4B32s', 0x27051956, 0, 0, len(code),
                         0x80100000, 0x80100000, zlib.crc32(code),
                         5, 5, 2, 0, b'parked XBurst2')
    return header[:4] + struct.pack('>I', zlib.crc32(header)) + header[8:] + code


def run(binary, out, mode, stock, wait_irq_insns):
    out.mkdir(parents=True, exist_ok=False)
    image = subprocess.check_output(['podman', 'image', 'inspect', '--format',
                                    '{{.Id}}', 'q2-qemu-build'], text=True).strip()
    prefix = ['podman', 'run', '--rm', '--network', 'none',
              '--security-opt', 'label=disable', '-v', f'{ROOT}:/w:ro',
              '-v', f'{out}:/out', '-w', '/out']
    name = 'q2-xburst0-' + uuid.uuid4().hex
    result = dict(passed=False, hardware=False, binary_sha256=digest(binary),
                  source_sha256=digest(SRC), runner_sha256=digest(Path(__file__)),
                  media_source_sha256=digest(SRC.with_name("xburst0-media.c")),
                  compiler_image=image, checks=[], accelerator=mode,
                  wait_irq_insns=wait_irq_insns)
    checks = result['checks']

    def check(label, condition):
        if not condition:
            raise ValueError(label)
        checks.append(label)

    try:
        firmware = out / 'mcu.bin'
        with (out / 'build.log').open('x') as log:
            for command in (
                ['mipsel-linux-gnu-gcc', '-march=mips32r2', '-msoft-float',
                 '-mno-abicalls', '-fno-pic', '-c', '/w/' + str(SRC.relative_to(ROOT)),
                 '-o', 'mcu.o'],
                ['mipsel-linux-gnu-gcc', '-march=mips32r2', '-msoft-float',
                 '-mno-abicalls', '-fno-pic', '-G0', '-Os', '-ffreestanding',
                 '-c', '/w/tests/q2/xburst0-media.c', '-o', 'media.o'],
                ['mipsel-linux-gnu-ld', '-Ttext', '0xf4000000', '-e', '_start',
                 'mcu.o', 'media.o', '-o', 'mcu.elf'],
                ['mipsel-linux-gnu-objcopy', '-O', 'binary', '-j', '.text',
                 'mcu.elf', 'mcu.bin']):
                subprocess.run(prefix + [image] + command, stdout=log,
                               stderr=subprocess.STDOUT, check=True, timeout=40)
        kernel = out / 'park.uImage'
        kernel.write_bytes(parked_kernel())
        card = out / 'card.img'
        samples = b''.join(struct.pack('<hh', i * 181 - 15000, 16000 - i * 233)
                           for i in range(128))
        with card.open('xb') as f:
            f.write(samples)
            f.truncate(1 << 20)
        result['card_sha256'] = digest(card)
        result.update(firmware_sha256=digest(firmware), kernel_sha256=digest(kernel))
        with tempfile.TemporaryDirectory(prefix='q2-xb0-') as sockdir, ExitStack() as stack:
            machine = 'q2,audio-wav=/out/wired.wav'
            if wait_irq_insns:
                machine += f',xburst0-wait-irq-insns={wait_irq_insns}'
            command = prefix + ['--name', name, '-v', f'{sockdir}:/io', image,
                    '/w/' + str(binary.relative_to(ROOT)), '-M', machine, '-S',
                    '-drive', 'if=sd,index=0,format=raw,file=/out/card.img,snapshot=on',
                    '-kernel', '/out/park.uImage', '-display', 'none', '-nic', 'none',
                    '-serial', 'null', '-monitor', 'none', '-accel',
                    'tcg,thread=' + ('single' if mode == 'icount' else 'multi'),
                    '-qtest', 'unix:/io/qt,server=on,wait=off',
                    '-qmp', 'unix:/io/qm,server=on,wait=off']
            if mode == 'icount':
                command += ['-icount', 'shift=3,sleep=on']
            result['command'] = command
            log = stack.enter_context((out / 'qemu.log').open('x'))
            proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)

            def stop():
                if proc.poll() is None:
                    subprocess.run(['podman', 'kill', name], capture_output=True, timeout=15)
                proc.wait(timeout=15)

            stack.callback(stop)

            def connect(path):
                sock = stack.enter_context(socket.socket(socket.AF_UNIX))
                sock.settimeout(5)
                end = time.monotonic() + 12
                while time.monotonic() < end and proc.poll() is None:
                    try:
                        sock.connect(sockdir + '/' + path)
                        return stack.enter_context(sock.makefile('rwb', buffering=0))
                    except (ConnectionRefusedError, FileNotFoundError):
                        time.sleep(.03)
                raise RuntimeError(f'QEMU socket {path} unavailable; see {log.name}')

            qt, qm = connect('qt'), connect('qm')
            json.loads(qm.readline())

            def qmp(cmd):
                qm.write((json.dumps(dict(execute=cmd)) + '\n').encode())
                while True:
                    msg = json.loads(qm.readline())
                    if 'event' in msg:
                        continue
                    if 'return' not in msg:
                        raise RuntimeError(msg)
                    return msg['return']

            def qtest(command):
                qt.write((command + '\n').encode())
                response = qt.readline().decode().strip().split()
                if not response or response[0] != 'OK':
                    raise RuntimeError((command, response))
                return response[1:]

            def wr(addr, value):
                qtest(f'writel {addr:#x} {value:#x}')

            def rd(addr):
                return int(qtest(f'readl {addr:#x}')[0], 0)

            def wait_for(label, addr, expected, mask=0xffffffff):
                end = time.monotonic() + 3
                while time.monotonic() < end:
                    actual = rd(addr)
                    if actual & mask == expected:
                        checks.append(label)
                        return
                    time.sleep(.005)
                raise ValueError(f'{label}: {addr:#x}={actual:#x}, expected {expected:#x} mask {mask:#x}')

            def upload(data):
                for i in range(0, len(data), 256):
                    block = data[i:i + 256]
                    qtest(f'write {TCSM + i:#x} {len(block)} 0x{block.hex()}')

            def start_wait_probe(mode):
                wr(DMCS, 1)
                for offset in (0, 12, 16, 20, 24, 60, 68, 72, 76, 80, 84, 88, 100, 104):
                    wr(STATE + offset, 0)
                wr(STATE + 64, mode)
                wr(DMINT, 3)
                wr(DMCS, 0)

            def rtc_control(value):
                wr(RTC + 0x3c, 0xa55a)
                wr(RTC, value)

            def wait_loop_epc(epc, cause):
                # The successor is a branch back to WAIT. The replay cap
                # may catch its delay slot or complete the branch first.
                wait_pc = epc if wait_irq_insns >= 2 else epc - 4
                return (0xf4000000 <= wait_pc < 0xf4000000 + firmware.stat().st_size
                        and rd(TCSM + wait_pc - 0xf4000000) == 0x42000020
                        and cause == (0x80000000 if wait_irq_insns == 1 else 0))

            def wait_sample(label):
                snapshot = dict(dmcs=rd(DMCS), dsr1=rd(INTC + 0x40),
                                dpr1=rd(INTC + 0x48), intctl=rd(STATE + 16),
                                epc=rd(STATE + 20), cause=rd(STATE + 24),
                                status=rd(STATE + 60), calls=rd(STATE + 12),
                                progress=rd(STATE + 76))
                result.setdefault('wait_samples', {})[label] = snapshot
                return snapshot

            qmp('qmp_capabilities')
            cpus = qmp('query-cpus-fast')
            check('three QEMU execution contexts', len(cpus) == 3)
            check('PDMA clock gated at power-on', rd(CLKGR0) & PDMA_GATE)
            check('PDMA reset values with no raw NAND BCH',
                  rd(DMCS) == 1 and rd(DMINT) == 3)
            wr(DMCS, 0x0055aae1)
            check('DMCS BCH status ignores writes and SC_OFF is writable',
                  rd(DMCS) == 0x0055aa01)
            wr(DMCS, 1)
            wr(DMINT, 2)
            check('AP cannot unmask normal mailbox while MCU reset is held',
                  rd(DMINT) == 3)
            wr(DMNMB, 0x12345678)
            check('AP cannot write mailbox while MCU reset is held',
                  rd(DMNMB) == 0 and rd(DMINT) == 3)
            wr(0x12407ffc, 0x44556677)
            wr(TCSM + 0x7ffc, 0xdeadbeef)
            wr(TCSM + 0x8000, 0x4205ec17)
            check('host TCSM stops at 32 KiB', rd(TCSM + 0x8000) == 0)
            upload(firmware.read_bytes())
            wr(0x210000, 0x53a91c4e)
            qmp('cont')
            check('no reply while reset held', rd(STATE) == 0 and rd(DMCS) == 1)
            wr(PDMA + 0x20, 0xffff)
            wr(PDMA + 0x24, 0)
            check('PDMA software IRQ registers reject host writes',
                  rd(PDMA + 0x20) == 0 and rd(PDMA + 0x24) == 0xffffffff)
            wr(DMCS, 0)
            # Keep running the application CPUs while the gate holds the MCU.
            time.sleep(.05)
            check('reset release alone leaves MCU idle while clock is gated',
                  rd(DMCS) == 0 and rd(STATE) == 0)
            wr(CLKGR0, rd(CLKGR0) & ~PDMA_GATE)
            wait_for('real reset-vector execution', STATE, 0x58423030)
            wait_for('MCU reached WAIT', DMCS, 0x80000000, 0x80000000)
            check('BCH status stays clear with MCU running', not rd(DMCS) & 0xe0)
            check('CP0 Status.ERL at reset', rd(STATE + 4) == 4)
            check('sticky Status bits and read-only IntCtl and Cause',
                  rd(STATE + 40) == 0x06000001 and rd(STATE + 44) == rd(STATE + 48) == 0)
            check('shared DDR in both directions', rd(0x210004) == rd(STATE + 8) == 0xac56e3b1)
            check('last TCSM word and independent boot SRAM',
                  rd(TCSM + 0x7ffc) == 0x13572468 and rd(0x12407ffc) == 0x44556677)
            wr(CPM + 0xbc, 1)
            check('masked external IRQ has source without pending',
                  rd(INTC + 0x40) & 2 and not rd(INTC + 0x48) & 2 and rd(STATE + 12) == 0)
            wr(INTC + 0x44, 0xfffffffd)
            wait_for('firmware sent return mailbox through IRQ handler', DMINT, 0x10003)
            check('INTC4 via IntCtl bit 0 and MCU acknowledgement',
                  rd(PDMA + 0x34) == rd(STATE + 16) == 1 and rd(CPM + 0xbc) == 0)
            epc = rd(STATE + 20)
            check('IRQ saved expected WAIT-loop EPC, BD and active EXL',
                  wait_loop_epc(epc, rd(STATE + 24)) and rd(STATE + 60) == 0x06000003)
            check('mailbox mask blocks Linux IRQ5', not (rd(0x12300000) & 32))
            wr(DMINT, 0x10002)
            check('AP unmask applies while MCU is running and asserts Linux IRQ5',
                  rd(DMINT) == 0x10002 and rd(0x12300000) & 32)
            wr(DMINT, 3)
            check('AP clears pending and masks Linux IRQ5', rd(DMINT) == 3
                  and not (rd(0x12300000) & 32))
            wr(DMINT, 0x10002)
            check('AP unmask cannot set pending or reassert Linux IRQ5',
                  rd(DMINT) == 2 and not (rd(0x12300000) & 32))
            wr(DMNMB, 0)
            check('AP cannot overwrite MCU mailbox or assert Linux IRQ5',
                  rd(DMNMB) == 1 and rd(DMINT) == 2 and
                  not (rd(0x12300000) & 32))
            wr(PDMA, (1 << 16) | (6 << 17))
            wr(PDMA + 0x1c, 1 << 6)
            wr(0x13420014 + 6 * 32, 2)
            wr(CPM + 0xbc, 1)
            wait_for('bound programmable-channel and external IRQ', PDMA + 0x34, 3)
            wait_for('handler returned through ERET', DMCS, 0x80000000, 0x80000000)
            wr(CPM + 0x20, rd(CPM + 0x20) | (1 << 21))
            wr(CPM + 0xbc, 1)
            check('clock-gated MCU retains pending external event', rd(STATE + 12) == 2)
            wr(CPM + 0x20, rd(CPM + 0x20) & ~(1 << 21))
            wait_for('clock restoration delivers pending IRQ', STATE + 12, 3)
            wr(DMCS, 1)
            wr(STATE, 0)
            wr(STATE + 32, 1)
            wr(DMCS, 0)
            wait_for('local software IRQ through IntCtl bit 2', PDMA + 0x34, 4)
            wait_for('MCU-only reset restarts firmware', STATE, 0x58423030)
            check('Status sticky bits survive software reset', rd(STATE + 4) == 0x06000004)
            wr(DMCS, 1)
            wr(STATE, 0)
            wr(STATE + 36, 1)
            wr(DMCS, 0)
            end = time.monotonic() + 3
            while 'XBurst0 halted: unsupported exception' not in (out / 'qemu.log').read_text():
                if time.monotonic() > end:
                    raise ValueError('missing diagnostic for guest COP1 instruction')
                time.sleep(.01)
            check('unavailable FPU contained on MCU', rd(STATE) == 0)
            wr(DMCS, 1)
            wr(STATE + 36, 0)
            wr(DMCS, 0)
            wait_for('recover after unsupported instruction', STATE, 0x58423030)
            qmp('system_reset')
            check('warm reset gates clock, holds MCU, clears pending and masks INTC4',
                  rd(CLKGR0) & PDMA_GATE and rd(DMCS) == 1 and rd(DMINT) == 3 and rd(INTC + 0x44) == 0xffffffff)

            wr(STATE, 0)
            wr(STATE + 32, 0)
            wr(CLKGR0, rd(CLKGR0) & ~PDMA_GATE)
            check('enabling the clock alone leaves MCU in reset',
                  rd(DMCS) == 1 and rd(STATE) == 0)
            wr(DMCS, 0)
            wait_for('MCU restart after chip reset', STATE, 0x58423030)
            check('chip reset cleared sticky Status', rd(STATE + 4) == 4)

            wr(INTC + 0x44, 0xfffffffd)
            start_wait_probe(1)
            wait_for('IE-disabled firmware reached WAIT', DMCS, 0x80000000)
            check('IE-disabled WAIT took the directed path', rd(STATE + 68) == 1)
            wr(CPM + 0xbc, 1)
            wait_for('external event reached INTC4 with MCU IE clear', INTC + 0x48, 2)
            time.sleep(.025)
            masked = wait_sample('irq_pending_with_ie_clear')
            check('IE clear holds WAIT with no resume or IRQ vector',
                  masked['dmcs'] == 0x80000000 and masked['calls'] == 0
                  and rd(STATE + 76) == 0 and rd(DMINT) == 3)
            start_wait_probe(2)
            wait_for('MCU reset restarted with a pending external source', STATE + 68, 2)
            check('pending request stays unhandled until IE is set',
                  rd(STATE + 12) == 0 and rd(INTC + 0x48) == 2 and rd(DMCS) == 0)
            wr(STATE + 72, 1)
            wait_for('pending before WAIT delivered when firmware enabled IE', DMINT, 0x10003)
            pending = wait_sample('irq_delivered_before_wait')
            first_wait = rd(STATE + 80)
            check('pre-WAIT exception resumes at the enable hazard barrier',
                  rd(STATE + 84) == 1 and pending['calls'] == pending['intctl'] == 1
                  and pending['epc'] == first_wait - 4 and pending['cause'] == 0
                  and pending['status'] & 7 == 3)
            wait_for('ERET resumed execution into WAIT', DMCS, 0x80000000)
            wr(DMINT, 3)
            wr(CPM + 0xbc, 1)
            wait_for('fresh IRQ delivered after reset and ERET', DMINT, 0x10003)
            after_reset = wait_sample('irq_arrived_after_wait')
            check('fresh IRQ saved expected EPC after WAIT',
                  after_reset['calls'] == 2 and
                  wait_loop_epc(after_reset['epc'], after_reset['cause']))

            for probe, guarded in ((3, False), (4, True)):
                label = 'guarded' if guarded else 'unguarded'
                start_wait_probe(probe)
                wait_for(f'{label} firmware checked for work', STATE + 68, probe)
                wr(CPM + 0xbc, 1)
                wait_for(f'{label} firmware handled IRQ in the WAIT window', DMINT, 0x10003)
                trapped = wait_sample(f'{label}_irq_in_window')
                check(f'{label} IRQ saved an EPC between the work check and WAIT',
                      rd(STATE + 80) <= trapped['epc'] < rd(STATE + 84)
                      and trapped['intctl'] == 1 and trapped['calls'] == 1
                      and trapped['dpr1'] == 0)
                wr(STATE + 72, 1)
                wait_for(f'{label} firmware returned to WAIT', DMCS, 0x80000000)
                slept = wait_sample(f'{label}_final_wait')
                check(f'{label} firmware observed the expected work count',
                      slept['calls'] == 1 and slept['progress'] == int(guarded))

            start_wait_probe(5)
            wait_for('dispatch window probe prepared post-WAIT markers', STATE + 68, 5)
            wait_for('dispatch window probe slept before any marker ran', DMCS, 0x80000000)
            check('no post-WAIT stores while asleep', rd(STATE + 100) == 0)
            wr(CPM + 0xbc, 1)
            wait_for('dispatch window entered IRQ handler', DMINT, 0x10003)
            window = wait_sample('post_wait_dispatch_window')
            window.update(stores_at_entry=rd(STATE + 104), wait_pc=rd(STATE + 80))
            check('IRQ entry follows the requested count of post-WAIT stores',
                  window['stores_at_entry'] == wait_irq_insns and window['cause'] == 0
                  and window['epc'] == window['wait_pc'] + (1 + wait_irq_insns) * 4)
            wait_for('ERET completed remaining post-WAIT stores', STATE + 100, 8)

            # A real modeled peripheral exercises the same path without an
            # AP write to the CPM software latch for each request.
            start_wait_probe(0)
            wr(INTC + 0x44, 0xfffffffd)
            wait_for('MCU slept before the pending-mailbox reset control', DMCS, 0x80000000)
            wr(CPM + 0xbc, 1)
            wait_for('MCU wrote a genuine masked pending mailbox', DMINT, 0x10003)
            stale_word = rd(DMNMB)
            wr(DMCS, 1)
            check('MCU reset clears normal mailbox pending but preserves its data',
                  stale_word == 1 and rd(DMNMB) == stale_word
                  and rd(DMCS) == 1 and rd(DMINT) == 3 and not rd(0x12300000) & 32)
            wr(DMCS, 0)
            wr(DMINT, 0x10002)
            check('unmask after MCU restart does not resurrect the old mailbox IRQ',
                  rd(DMNMB) == stale_word and rd(DMINT) == 2 and not rd(0x12300000) & 32)
            wr(DMINT, 3)

            start_wait_probe(0)
            wr(INTC + 0x44, 0xffffffff)
            wait_for('MCU returned to WAIT before enabling periodic RTC', DMCS, 0x80000000)
            rtc_control(0x21)
            wait_for('masked RTC asserted its INTC4 source', INTC + 0x40, 1)
            check('RTC with DMR1 masked leaves MCU asleep',
                  rd(INTC + 0x48) == 0 and rd(DMCS) == 0x80000000 and rd(STATE + 12) == 0)
            wr(INTC + 0x44, 0xfffffffe)
            for expected in range(1, 4):
                wait_for(f'RTC update {expected} entered the handler', DMINT, 0x10003)
                timer = wait_sample(f'rtc_update_{expected}')
                check(f'RTC update {expected} acknowledged through the peripheral',
                      timer['calls'] == expected and timer['intctl'] == 1
                      and rd(STATE + 88) == 1 and timer['dpr1'] == 0)
                wait_for(f'RTC update {expected} returned to WAIT', DMCS, 0x80000000)
                wr(DMINT, 3)
            rtc_control(1)
            wr(INTC + 0x44, 0xffffffff)

            start_wait_probe(0)
            wr(STATE + 108, 0)
            uart_clock = rd(CPM + 0x20)
            wr(CPM + 0x20, uart_clock & ~(1 << 15))
            wr(INTC + 0x44, 0xffffffff ^ UART1_INT)
            wait_for('MCU slept before UART1 stimulus', DMCS, 0x80000000)
            wr(UART1 + 4, 2)  # IER.TDRIE; leave reset UFCR.UME clear
            time.sleep(.025)
            uart_disabled = wait_sample('uart1_ier_only')
            uart_disabled.update(ier=rd(UART1 + 4), iir=rd(UART1 + 8) & 15)
            check('UART1 IER alone cannot assert INTC4 or wake MCU',
                  uart_disabled['ier'] == 2 and uart_disabled['iir'] == 1
                  and not (uart_disabled['dsr1'] & UART1_INT)
                  and not (uart_disabled['dpr1'] & UART1_INT)
                  and uart_disabled['calls'] == 0 and uart_disabled['dmcs'] == 0x80000000)
            wr(UART1 + 8, 0x10)  # UFCR.UME, no FIFO changes
            wait_for('enabling UART1 delivered a real TX request IRQ', DMINT, 0x10003)
            uart_enabled = wait_sample('uart1_ume_enabled')
            uart_enabled.update(iir_at_entry=rd(STATE + 108), dpr1_at_entry=rd(STATE + 88))
            check('MCU acknowledged UART1 TX request and cleared INTC4',
                  uart_enabled['calls'] == uart_enabled['intctl'] == 1
                  and uart_enabled['dpr1_at_entry'] & UART1_INT
                  and uart_enabled['iir_at_entry'] & 15 == 2
                  and not (uart_enabled['dpr1'] & UART1_INT)
                  and wait_loop_epc(uart_enabled['epc'], uart_enabled['cause']))
            wait_for('UART1 IRQ handler returned to WAIT', DMCS, 0x80000000)
            wr(DMINT, 3)
            wr(UART1 + 8, 0)  # clear UME explicitly
            wr(UART1 + 4, 2)
            time.sleep(.025)
            uart_re_disabled = wait_sample('uart1_ume_cleared')
            check('clearing UME blocks later TX request with IER still writable',
                  rd(UART1 + 4) == 2 and rd(UART1 + 8) & 15 == 1
                  and not (uart_re_disabled['dpr1'] & UART1_INT)
                  and uart_re_disabled['calls'] == 1 and uart_re_disabled['dmcs'] == 0x80000000)
            wr(UART1 + 4, 0)
            wr(INTC + 0x44, 0xffffffff)
            wr(CPM + 0x20, uart_clock)

            wr(DMCS, 1)
            wr(STATE, 0)
            wr(STATE + 12, 0)
            wr(STATE + 92, 0)
            wr(STATE + 96, 0)
            wr(STATE + 52, 1)
            wr(STATE + 56, 0xffff)
            wr(INTC + 0x38, 0xfffffffe)
            wr(DMCS, 0)
            wait_for('MSC2 firmware completed', STATE, 0x58423030)
            check('MCU read generated card sector through SDHCI', rd(STATE + 56) == 0)
            wait_for('MCU slept before starting audio transmitter', DMCS, 0x80000000)
            check('audio completion absent before transmitter starts',
                  rd(AUDIO + 0x100c) >> 16 == 64 and rd(STATE + 12) == 0
                  and not (rd(INTC + 0x3c) & 1))
            wr(AUDIO + 0x6024, 8)
            wait_for('audio DMA completion woke MCU from WAIT', DMINT, 0x10003)
            audio = wait_sample('audio_dma_complete')
            audio.update(dpr0_at_entry=rd(STATE + 92), dma_status_at_entry=rd(STATE + 96),
                         dpr0_after_ack=rd(INTC + 0x3c))
            check('firmware observed audio DMA channel completion and cleared IRQ',
                  audio['calls'] == audio['intctl'] == audio['dpr0_at_entry'] == 1
                  and audio['dma_status_at_entry'] == 0x28 and not (audio['dpr0_after_ack'] & 1)
                  and wait_loop_epc(audio['epc'], audio['cause']))
            wait_for('audio IRQ handler returned to WAIT', DMCS, 0x80000000)
            end = time.monotonic() + 3
            records = []
            while time.monotonic() < end:
                records = pcm_capture.read(out / 'wired.wav.pcm')
                if sum(row['frames'] for row in records) >= 128:
                    break
                time.sleep(.005)
            check('audio DMA emitted all 128 stereo frames', len(records) > 0 and
                  all((row['rate'], row['channels'], row['width']) == (48000, 2, 2)
                      for row in records) and
                  b''.join(row['data'] for row in records) == samples)
            check('synthetic card input preserved', digest(card) == result['card_sha256'])
            wr(DMCS, 1)
            if stock:
                data = stock.read_bytes()
                result['stock_sha256'] = digest(stock)
                check('known independent stock fixture',
                      result['stock_sha256'] == 'c1dd1fb1099cf8335af11c83464031918e216b04c546e84c9549c60af7538943')
                upload(data)
                wr(DMCS, 0)
                wait_for('stock firmware initialized software IRQ mask',
                         INTC + 0x44, 0, 2)
                wr(CPM + 0xbc, 1)
                wait_for('stock IRQ dispatcher cleared software interrupt', CPM + 0xbc, 0)
                wr(DMCS, 1)
            qmp('quit')
            check('clean QEMU exit', proc.wait(timeout=10) == 0)
        result['passed'] = True
    except Exception as exc:
        result['error'] = str(exc)
        raise
    finally:
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--stock', type=Path)
    parser.add_argument('--mode', choices=['icount', 'multi'], default='icount')
    parser.add_argument('--wait-irq-insns', type=int, choices=range(9), default=0)
    args = parser.parse_args()
    with (ROOT / 'build/emulator-benchmark.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run(args.binary.resolve(), args.out.resolve(), args.mode, args.stock, args.wait_irq_insns)
