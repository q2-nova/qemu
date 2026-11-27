"""Witness shared by the physical and guest XBurst0 WAIT runners."""

import sys


FIELDS = tuple((
    "wait_masked wait_via_intc wait_via_pdma wait_irqs wait_phase wait_dmcs "
    "wait_dmint wait_dsr wait_dpr wait_epc wait_resume wait_intctl wait_status "
    "wait_cause wait_mask_before wait_mask_after wait_restart"
).split())


UART1_FIELDS = ("wait_via_uart1", "uart1_ier_before", "uart1_ier_after", "uart1_iir")


BOUNDARY_FIELDS = (
    "boundary_unguarded_epc", "boundary_guarded_epc", "boundary_start",
    "boundary_end", "boundary_unguarded_sleep", "boundary_skipped",
    "boundary_guarded_reply", "boundary_pending_before", "boundary_pending_held",
    "boundary_pending_reset", "boundary_post_reset_quiet", "boundary_reset_dmcs", "boundary_rejected", "boundary_old_reply",
    "boundary_fresh_reply", "boundary_fresh_count", "boundary_phase",
)


def validate_wait(fields, count, uart1=False):
    # The intervention order is balanced across the two Linux CPUs.
    expected = {
        "wait_masked": count, "wait_via_intc": 0 if uart1 else count // 2,
        "wait_via_pdma": 0 if uart1 else count // 2, "wait_irqs": count, "wait_phase": 6,
        "wait_dmint": 2 if uart1 else (0x10003 if count % 4 == 0 else 0x10002),
        "wait_mask_before": 0xffffffff, "wait_mask_after": 0xffffffff,
        "wait_restart": 0,
    }
    if uart1:
        expected.update(wait_via_uart1=count, uart1_ier_before=0, uart1_ier_after=0)
        if fields["uart1_iir"] & 0xf != 2:
            raise ValueError("UART1 did not identify a transmit-data-request interrupt")
    for name, value in expected.items():
        if fields[name] != value:
            raise ValueError(f"WAIT witness {name}: expected {value}, observed {fields[name]}")
    source = 1 << (14 if uart1 else 5)
    if (not fields["wait_dmcs"] & (1 << 31) or fields["wait_dpr"] & source
            or bool(fields["wait_dsr"] & source) != (not uart1 and count % 4 == 2)):
        raise ValueError("WAIT masked observation lacks sleep or the expected source state")
    offset = fields["wait_epc"] - fields["wait_resume"]
    if (not 0xf4000004 <= fields["wait_resume"] <= fields["wait_epc"] < 0xf4004000
            or not 0 <= offset < 32 or fields["wait_epc"] % 4
            or not fields["wait_intctl"] & 1 or fields["wait_status"] & 7 != 3
            or fields["wait_cause"] & 0x8000007c):
        raise ValueError("WAIT interrupt dispatch or interrupted PC differs")


def validate_boundary(fields):
    expected = {
        "boundary_unguarded_sleep": 1 << 31, "boundary_skipped": 1,
        "boundary_guarded_reply": 102, "boundary_pending_before": 0x10003,
        "boundary_pending_held": 3, "boundary_pending_reset": 3,
        "boundary_post_reset_quiet": 1, "boundary_reset_dmcs": 1,
        "boundary_rejected": 1, "boundary_old_reply": 103,
        "boundary_fresh_reply": 104, "boundary_fresh_count": 1, "boundary_phase": 6,
    }
    for name, value in expected.items():
        if fields[name] != value:
            raise ValueError(f"WAIT boundary {name}: expected {value}, observed {fields[name]}")
    start, end = fields["boundary_start"], fields["boundary_end"]
    if not 0xf4000000 <= start < end < 0xf4004000 or end - start != 12:
        raise ValueError("WAIT boundary covers an invalid instruction range")
    for name in ("boundary_unguarded_epc", "boundary_guarded_epc"):
        if not start <= fields[name] < end or fields[name] % 4:
            raise ValueError(f"{name} is outside the last-check window")


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    extra = {"uart1": UART1_FIELDS, "boundary": BOUNDARY_FIELDS}
    print(" ".join(FIELDS + extra.get(mode, ())))
