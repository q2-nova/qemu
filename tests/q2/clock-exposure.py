#!/usr/bin/env python3
"""Check independent clock availability and DDR controller residency in qtest."""
import argparse
import json
from pathlib import Path

import energy_qtest

CPM = 0x10000000
DDR = 0x13010000
STOCK_CPCCR = 0x9A094410
TICK = 100_000_000


def run(qt, ctl, checks):
    def qtest(command):
        qt.write(command.encode() + b'\n')
        response = qt.readline().decode()
        assert response.startswith('OK'), response
        return response

    def write(base, offset, value):
        qtest(f'writel {base + offset:#x} {value:#x}')

    def query(name):
        ctl.write(name.encode() + b'\n')
        response = ctl.readline().decode()
        assert response.startswith('ok '), response
        return json.loads(response[3:])

    def snapshot():
        return query('clock-json')

    def step(delta=TICK):
        qtest(f'clock_step {delta}')

    def rates(observed, **expected):
        actual = {name: observed['clocks'][name]['hz'] for name in expected}
        assert actual == expected, (actual, expected)

    def delta(before, after, name, field):
        return after['clocks'][name][field] - before['clocks'][name][field]

    power = query('power-json')['components']
    initial = snapshot()
    for offset, word in ((0, STOCK_CPCCR), (0x10, 0x03100869),
                         (0x14, 0x07C04849), (0x18, 0x03101869),
                         (0x2C, 0xA0000001)):
        assert int(qtest(f'readl {CPM + offset:#x}').split()[1], 0) == word
    assert initial['ddr_controller']['available']
    checks.append('Direct kernel receives the exact settled SPL clock words')
    policy = initial['ddr_controller']['automatic_idle_policy']
    for offset, word in ((0x10, 0xb092), (0x28, 1), (0x30, 0x31000101)):
        for base in (DDR, 0x134f0000):
            assert int(qtest(f'readl {base + offset:#x}').split()[1], 0) == word
    assert policy['active_powerdown'] and policy['powerdown_timer_code'] == 3
    assert policy['powerdown_clock_control'] and policy['self_refresh_clock_control']
    assert policy['automatic_residency_modeled'] is False
    step()
    accrued = snapshot()['ddr_controller']
    for key in ('automatic_powerdown_configured_ns', 'automatic_self_refresh_configured_ns'):
        assert accrued['automatic_idle_policy'][key] - policy[key] == TICK
    assert accrued['self_refresh_ns'] == initial['ddr_controller']['self_refresh_ns']
    assert accrued['unavailable_ns'] == initial['ddr_controller']['unavailable_ns']
    checks.append('SPL policy accumulates configuration time without blocking DRAM or inventing residency')

    write(CPM, 0x74, (1 << 30) | 4)
    for offset, divider in ((0x68, 15), (0xA4, 7), (0xA8, 7)):
        write(CPM, offset, (1 << 30) | divider)
    write(CPM, 0x7C, (1 << 30) | (1 << 29) | (1 << 20) | 25)
    clocks = snapshot()
    rates(clocks, apll=1_200_000_000, mpll=1_500_000_000, epll=300_000_000,
          cpu=1_200_000_000, l2cache=600_000_000, ahb0=300_000_000,
          ahb2=300_000_000, pclk=150_000_000, ddr=750_000_000,
          sfc_wire=75_000_000, msc0_wire=23_437_500, msc1_wire=46_875_000,
          msc2_wire=46_875_000, i2s1=12_000_000)
    checks.append('SPL handoff reproduces CPU, L2, fabric and DDR rates')

    step()
    write(CPM, 0x00, STOCK_CPCCR | 1)  # change CPU divider only
    step()
    updated = snapshot()
    for name, cycles in (('cpu', 180_000_000), ('l2cache', 120_000_000),
                         ('ahb0', 60_000_000), ('pclk', 30_000_000),
                         ('i2s1', 2_400_000),
                         ('ddr', 150_000_000)):
        assert delta(clocks, updated, name, 'cycles') == cycles
        assert delta(clocks, updated, name, 'nonzero_ns') == 2 * TICK
    rates(updated, cpu=600_000_000, l2cache=600_000_000)
    checks.append('CPU-only divider changes cumulative cycles without scaling other clocks')

    gate0, gate1 = updated['clkgr0'], updated['clkgr1']
    write(CPM, 0x20, gate0 | (1 << 29) | (1 << 28) | (1 << 2))
    write(CPM, 0x28, gate1 | (1 << 25) | (1 << 9))
    write(CPM, 0x2C, 0xA8000001)  # stop DDR CGU output only
    step()
    gated = snapshot()
    rates(gated, ahb0=0, pclk=0, sfc_wire=0, msc2_wire=0, i2s1=0,
          ahb2=300_000_000, ddr=0)
    assert gated['ddr_controller']['available']
    assert delta(updated, gated, 'ahb2', 'nonzero_ns') == TICK
    for name in ('ahb0', 'pclk', 'sfc_wire', 'msc2_wire', 'i2s1', 'ddr'):
        assert delta(updated, gated, name, 'nonzero_ns') == 0
        assert delta(updated, gated, name, 'cycles') == 0
    checks.append('Active-low fabric/peripheral gate and DDR stop act independently')

    write(CPM, 0x20, gate0)
    write(CPM, 0x28, gate1)
    write(CPM, 0x2C, 0xA0000001)
    write(DDR, 0x20, 0)
    write(DDR, 0x28, 0)
    before_manual = snapshot()['ddr_controller']['automatic_idle_policy']
    write(DDR, 0x10, 0x20)  # self refresh request
    step()
    refreshed = snapshot()
    write(DDR, 0x2000, 8)  # DFI init start
    write(DDR, 0x1084, 2)  # PHY PLL down
    step()
    down = snapshot()
    write(DDR, 0x1084, 0)
    write(DDR, 0x2000, 0)
    write(DDR, 0x10, 0)  # exit refresh, awaiting training
    step()
    write(DDR, 0x1008, 1)
    write(DDR, 0x1008, 0)
    trained = snapshot()
    for readings, dt, pll, available in ((refreshed, TICK, 0, False),
                                          (down, 2 * TICK, TICK, False),
                                          (trained, 2 * TICK, TICK, True)):
        state = readings['ddr_controller']
        assert state['self_refresh_ns'] == dt
        assert state['phy_pll_down_ns'] == pll
        assert state['available'] == available
        rates(readings, ddr=750_000_000)
    assert trained['ddr_controller']['unavailable_ns'] == 3 * TICK
    for key in ('automatic_powerdown_configured_ns', 'automatic_self_refresh_configured_ns'):
        assert trained['ddr_controller']['automatic_idle_policy'][key] == before_manual[key]
    checks.append('DDR controller refresh, PHY stop and retraining are separate from CGU rate')

    current = query('power-json')['components']
    assert set(current) == set(power)
    assert current['cpu0']['ma'] == power['cpu0']['ma']
    assert current['base']['ma'] == power['base']['ma']
    checks.append('Clock telemetry adds no component or CPU/base coefficient changes')
    return dict(final_clock=trained)


def raw_reset(qt, ctl, checks):
    def read(address):
        qt.write(f'readl {address:#x}\n'.encode())
        response = qt.readline().decode().split()
        assert response[0] == 'OK', response
        return int(response[1], 0)

    assert read(0x12401100) == 0x45474e49, 'BootROM did not load the INGE header'
    for offset in (0x10, 0x14, 0x18):
        assert read(CPM + offset) == 0x03100809, 'raw NAND inherited a settled PLL'
    assert read(CPM + 0x2c) == 0, 'raw NAND inherited a settled DDR tree'
    assert read(DDR + 0x10) == 0x7040
    assert read(DDR + 0x30) == 0, 'raw NAND inherited the settled DDR auto-refresh count'
    assert read(CPM + 4) == 0x00001f00, 'common BootROM handoff changed'
    checks.append('Raw NAND copies SPL to TCSM without applying direct-kernel PLL/DDR handoff')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--stock-nand', type=Path,
                        help='check the pre-SPL NAND reset with the retained image')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    if args.stock_nand:
        nand = args.stock_nand.resolve()
        energy_qtest.run(args.qemu, args.out.resolve(), __file__, raw_reset,
                         machine='q2,boot-source=nand', direct_kernel=False,
                         extra=['-snapshot', '-drive', f'file={nand},if=mtd,format=raw'],
                         inputs=[nand])
    else:
        energy_qtest.run(args.qemu, args.out.resolve(), __file__, run)
