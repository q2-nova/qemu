"""Read the emulator's digital PCM stream without losing format transitions.

Observation times describe model ticks, not analog output or individual sample
timestamps. No silence is invented across idle intervals or underruns.
"""
import struct
from pathlib import Path

MAGIC = b"Q2PCM001"
HEADER = struct.Struct("<QIIII")
MAX_BYTES = 64 * 1024 * 1024


def read(path):
    path = Path(path)
    if path.stat().st_size > MAX_BYTES:
        raise ValueError("PCM capture exceeds bounded reader")
    records = []
    with path.open("rb") as stream:
        if stream.read(8) != MAGIC:
            raise ValueError("unknown PCM capture version")
        consumed = 8
        while True:
            header = stream.read(HEADER.size)
            if not header:
                return records
            if len(header) != HEADER.size:
                raise ValueError("truncated PCM record header")
            timestamp, rate, channels, width, frames = HEADER.unpack(header)
            size = channels * width * frames
            if not (1 <= rate <= 768000 and 1 <= channels <= 16 and width in (1, 2, 4)
                    and frames > 0 and size <= 4096):
                raise ValueError("invalid PCM record dimensions")
            consumed += HEADER.size + size
            if consumed > MAX_BYTES:
                raise ValueError("PCM capture grew beyond bound")
            data = stream.read(size)
            if len(data) != size:
                raise ValueError("truncated PCM samples")
            records.append(dict(time_ns=timestamp, rate=rate, channels=channels,
                                width=width, frames=frames, data=data))


def exact(records, rate, channels, width, expected):
    """Independent expected bytes, including silent onset; reject wrong domains."""
    if not records or any((r['rate'], r['channels'], r['width']) !=
                          (rate, channels, width) for r in records):
        raise ValueError("unexpected PCM format at transition")
    actual = b''.join(r['data'] for r in records)
    if actual != expected:
        mismatch = next((i for i, (a, b) in enumerate(zip(actual, expected)) if a != b),
                        min(len(actual), len(expected)))
        raise ValueError(f"PCM differs at byte {mismatch}; actual={len(actual)} expected={len(expected)}")
