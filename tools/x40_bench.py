#!/usr/bin/env python3
"""Offline X40 intensity analysis and opt-in ME01 vibration-only bench.

The BLE write format and position masks are based on Pawel11223/TrueShifter.
No external Player is used. Do not use the test effects on a person.
An arbitrary X40 frame can be analyzed offline, but never transmitted by
this tool; hardware output is limited to the predefined tests below.
"""
import argparse
import asyncio
from dataclasses import dataclass

SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
MASKS = (0x8000, 0x0400, 0x4000, 0x0200, 0x2000, 0x0100, 0x1000, 0x0080, 0x0800, 0x0040)
ZONE_NAMES = ("front left", "back left", "back right", "front right")
MIN_SPACING_MS = 150


@dataclass(frozen=True)
class IntensityGroup:
    level: int
    motors: tuple[int, ...]
    masks: tuple[int, int, int, int]


def masks_for(motors):
    result = [0] * 4
    for motor in motors:
        if not isinstance(motor, int) or not 0 <= motor < 40:
            raise ValueError("Motor index must be 0..39")
        result[motor // 10] |= MASKS[motor % 10]
    return tuple(result)


def analyze(payload):
    """Preserve the 40 independent 4-bit values, without writing BLE."""
    if len(payload) != 20:
        raise ValueError("X40 motor frame must contain exactly 20 bytes")
    levels = tuple(v for byte in payload for v in (byte >> 4, byte & 15))
    groups = []
    for level in range(1, 16):
        motors = tuple(i for i, value in enumerate(levels) if value == level)
        if motors:
            groups.append(IntensityGroup(level, motors, masks_for(motors)))
    return levels, tuple(groups)


def frame(motors, level, duration_ms):
    """Build only a conservative, finite vibration-only bench request."""
    if len(motors) not in (1, 2, 3, 4) or len(set(motors)) != len(motors):
        raise ValueError("Bench permits at most four distinct motors")
    if not isinstance(level, int) or not 0 < level <= 35:
        raise ValueError("Bench level must be 1..35")
    if duration_ms not in (150, 1000, 2000, 4000, 8000):
        raise ValueError("Unsupported bench duration")
    return (bytes((0x68, 0x68, 1, 1, 0, 0, 0, duration_ms >> 8,
                   duration_ms & 255, level, level))
            + b"".join(group.to_bytes(2, "big") for group in masks_for(motors))
            + b"\x16")


# Each case sends no more than four explicitly bounded vibration frames.
# The durations and two-track observations are bench-only, not real-time
# firmware guarantees.
CASES = {
    "map": tuple(((i,), 28, 150, 2000) for i in (0, 10, 20, 30)),
    "equal": (((0, 30), 28, 150, 400),),
    "cluster": (((4,), 35, 2000, MIN_SPACING_MS), ((2, 5, 6), 15, 2000, 2400)),
    "duration": (((0,), 20, 4000, MIN_SPACING_MS), ((20,), 20, 8000, 8500)),
    "level-a": (((0,), 15, 4000, MIN_SPACING_MS), ((20,), 35, 4000, 4500)),
    "level-b": (((0,), 35, 4000, MIN_SPACING_MS), ((20,), 15, 4000, 4500)),
}


# Finite batches observed directly on an ME01. Entire 20-byte track frames
# are concatenated; each batch is sent in one write only if the negotiated
# characteristic capacity is large enough.
BATCH_CASES = {
    "batch2": (((0,), 20, 4000), ((20,), 20, 8000)),
    "batch3": (((0,), 15, 1000), ((30,), 25, 2000), ((20,), 35, 4000)),
    "batch6": (((0,), 15, 1000), ((8,), 20, 2000), ((10,), 24, 1000),
               ((18,), 28, 2000), ((20,), 32, 4000), ((30,), 35, 8000)),
}


def batch_payload(case):
    effects = BATCH_CASES[case]
    if not 1 <= len(effects) <= 6:
        raise ValueError("Bench batches are limited to six complete tracks")
    return b"".join(frame(motors, level, duration)
                    for motors, level, duration in effects)


async def direct(name, case):
    from bleak import BleakClient, BleakScanner
    found = await BleakScanner.discover(timeout=8, return_adv=True)
    matches = [d for d, a in found.values()
               if (a.local_name or d.name or "").casefold() == name.casefold()]
    if len(matches) != 1:
        raise RuntimeError(f"Expected exactly one device named {name!r}; found {len(matches)}")
    async with BleakClient(matches[0], timeout=15) as conn:
        svc = conn.services.get_service(SERVICE)
        if not svc:
            raise RuntimeError("Expected service missing; no vibration sent")
        rx, tx = svc.get_characteristic(RX), svc.get_characteristic(TX)
        if not rx or not tx or "write-without-response" not in rx.properties or "notify" not in tx.properties:
            raise RuntimeError("Unexpected characteristics; no vibration sent")
        print("Direct BLE link and expected GATT verified", flush=True)

        def notify(_, data):
            if len(data) == 20 and data[:2] == b"hh" and data[3] == 0x81:
                print("Battery telemetry:", int.from_bytes(data[9:11], "big"), "mV", flush=True)

        await conn.start_notify(tx, notify)
        try:
            if case is None:
                await asyncio.sleep(1)
            elif case in BATCH_CASES:
                payload = batch_payload(case)
                # Windows can initially report the default 20-byte capacity;
                # permit the connection to finish the negotiated MTU update.
                for _ in range(10):
                    if rx.max_write_without_response_size >= len(payload):
                        break
                    await asyncio.sleep(.2)
                if rx.max_write_without_response_size < len(payload):
                    raise RuntimeError("Negotiated write capacity too small; no vibration sent")
                print("Negotiated write capacity:", rx.max_write_without_response_size, "bytes", flush=True)
                await conn.write_gatt_char(rx, payload, response=False)
                await asyncio.sleep(max(x[2] for x in BATCH_CASES[case])/1000 + .5)
                print(f"{len(payload)//20} bounded tracks sent in one write; physical observation required.", flush=True)
            else:
                for motors, level, duration, pause in CASES[case]:
                    await conn.write_gatt_char(rx, frame(motors, level, duration), response=False)
                    await asyncio.sleep(pause / 1000)
                print("Bounded vibration frames sent; physical observation required.", flush=True)
        finally:
            await conn.stop_notify(tx)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    offline = sub.add_parser("plan", help="Analyze a complete 20-byte X40 frame; no Bluetooth")
    offline.add_argument("hex")
    for command in ("probe", "bench"):
        p = sub.add_parser(command)
        p.add_argument("--name", required=True, help="Exact advertised name of your vest")
        if command == "bench":
            p.add_argument("--case", required=True, choices=tuple(CASES)+tuple(BATCH_CASES))
            p.add_argument("--unoccupied-ems-disconnected", required=True, action="store_true",
                           help="Confirm vest is unoccupied and EMS electrodes physically disconnected")
    args = parser.parse_args()
    if args.command == "plan":
        levels, groups = analyze(bytes.fromhex(args.hex))
        print("40 raw motor levels:", levels)
        for group in groups:
            print(f"Level {group.level}: motors={group.motors}, masks=",
                  [f"{mask:04x}" for mask in group.masks])
        span = max(0, len(groups) - 1) * MIN_SPACING_MS
        print(f"{len(groups)} distinct nonzero levels; first-to-last start span at 150ms spacing: {span} ms.")
        if len(groups) > 7:
            print("More than seven intensity groups; manufacturer warns of overloaded multi-track effects.")
        print("Offline analysis only. No timing fidelity asserted or BLE packets sent.")
    else:
        asyncio.run(direct(args.name, getattr(args, "case", None)))


if __name__ == "__main__":
    main()
