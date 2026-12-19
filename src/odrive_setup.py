"""Configure, calibrate and compare the drive ODrives over USB, all plugged-in ones at once.

Plug in one ODrive or all four (a USB hub is fine), lift the wheels, keep the robot ESP32 off (it drives the ODrives
over CAN), then from src/:

    python odrive_setup.py               config -> save -> calibrate all in parallel -> save -> report
    python odrive_setup.py --nodes 3     only BLodrv3
    python odrive_setup.py --no-calibrate     config + save only (e.g. new spinout thresholds)
    python odrive_setup.py --calibrate-only   calibrate + save only
    python odrive_setup.py --report      change nothing: print the table, back up and diff the configs

Settings live in odrive_settings.py. Only values that differ are written, and an ODrive is only saved (which reboots
it) when something changed. Every run ends with a report: node, measured phase resistance and inductance, spinout
thresholds and current limits per ODrive, plus each full config backed up to src/odrive_configs/ and every setting
that differs between the ODrives. ODrives not plugged in are compared from their newest backup there, so doing them
one at a time still compares all four.
"""
import argparse
import asyncio
import json
import math
import struct
import time
from pathlib import Path

from odrive.device_manager import find_async
from odrive.enums import (AxisState, ControlMode, EncoderId, InputMode, MotorType, ODriveError, ProcedureResult,
                          Protocol, Rs485EncoderMode)
from odrive.legacy_config import backup_config
from odrive.runtime_device import RuntimeDevice
from odrive.utils import call_rebooting_function, format_errors

import odrive_settings as settings

FIND_TIMEOUT = 10.0        # [s] to find the first ODrive (or --count of them) on USB
MORE_ODRIVES_TIMEOUT = 3.0  # [s] to wait for one more ODrive before taking the ones found as all plugged in
MAX_ODRIVES = 4
CALIBRATION_TIMEOUT = 60.0  # [s] per FULL_CALIBRATION_SEQUENCE
CONFIG_BACKUP_DIR = Path(__file__).parent / "odrive_configs"
MEASURED_PATHS = {"R [ohm]": "axis0.config.motor.phase_resistance",
                  "L [uH]": "axis0.config.motor.phase_inductance"}
REPORT_PATHS = {"elec thr [W]": settings.SPINOUT_ELECTRICAL_POWER_THRESHOLD_PATH,
                "mech thr [W]": settings.SPINOUT_MECHANICAL_POWER_THRESHOLD_PATH,
                "soft max [A]": settings.CURRENT_SOFT_MAX_PATH,
                "hard max [A]": settings.CURRENT_HARD_MAX_PATH}
# Settings that differ between ODrives by design; left out of the diff.
EXPECTED_TO_DIFFER = ("node_id", "phase_resistance", "phase_inductance", "offset", "serial")
CONFIG_NAMES = {"math": math, "MotorType": MotorType, "ControlMode": ControlMode, "InputMode": InputMode,
                "Protocol": Protocol, "EncoderId": EncoderId, "Rs485EncoderMode": Rs485EncoderMode,
                "True": True, "False": False}


class Board:
    def __init__(self, dev: RuntimeDevice):
        self.dev = dev
        self.serial = dev.serial_number
        self.node = None

    @property
    def name(self):
        return f"node {self.node} {settings.NODE_NAMES.get(self.node, '?')} ({self.serial})"

    async def optional(self, path):
        return await self.dev.read(path) if self.dev.has_property(path) else None

    async def save(self):
        self.dev = await call_rebooting_function(self.dev, "save_configuration")


def same_value(a, b):
    if isinstance(a, float) or isinstance(b, float):
        return struct.pack("<f", float(a)) == struct.pack("<f", float(b))   # ODrive stores float32; NaN == NaN
    return a == b


def same_config_value(a, b):
    numbers = (int, float)
    return same_value(a, b) if isinstance(a, numbers) and isinstance(b, numbers) else a == b


def wanted_config(board: Board):
    wanted = {path: eval(source, {"__builtins__": {}}, CONFIG_NAMES)
              for path, source in settings.node_config(board.node).items()}
    if board.serial in settings.NODE_BY_SERIAL:
        wanted[settings.NODE_ID_PATH] = settings.NODE_BY_SERIAL[board.serial]
    return wanted


async def configure(board: Board):
    wanted = wanted_config(board)
    missing = [path for path in wanted if not board.dev.has_property(path)]
    for path in missing:
        print(f"{board.name}: no setting {path} on this firmware, skipped")
        del wanted[path]
    current = dict(zip(wanted, await board.dev.read_multiple(list(wanted))))
    changes = {path: value for path, value in wanted.items() if not same_value(current[path], value)}
    for path, value in changes.items():
        await board.dev.write(path, value)
        print(f"{board.name}: {path} {current[path]} -> {value}")
    if changes:
        await board.save()
        board.node = await board.dev.read(settings.NODE_ID_PATH)
        print(f"{board.name}: saved {len(changes)} change(s)")
    else:
        print(f"{board.name}: already up to date")


async def feed_watchdog(board: Board):
    if board.dev.has_function("axis0.watchdog_feed"):
        await board.dev.call_function("axis0.watchdog_feed")


async def wait_for_state(board: Board, leave_idle: bool, timeout: float):
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        await feed_watchdog(board)
        idle = await board.dev.read("axis0.current_state") == AxisState.IDLE
        if idle != leave_idle:
            return True
        await asyncio.sleep(0.1)
    return False


async def calibrate(board: Board):
    await board.dev.call_function("clear_errors")
    await board.dev.write("axis0.requested_state", AxisState.FULL_CALIBRATION_SEQUENCE)
    started = time.monotonic()
    try:
        if not await wait_for_state(board, leave_idle=True, timeout=1.0):
            print(f"{board.name}: calibration did not start")
            print(await format_errors(board.dev))
            return False
        if not await wait_for_state(board, leave_idle=False, timeout=CALIBRATION_TIMEOUT):
            print(f"{board.name}: calibration still running after {CALIBRATION_TIMEOUT:.0f} s, stopped")
            return False
    finally:
        await board.dev.write("axis0.requested_state", AxisState.IDLE)
    result = ProcedureResult(await board.dev.read("axis0.procedure_result"))
    if result != ProcedureResult.SUCCESS:
        reason = ODriveError(await board.dev.read("axis0.disarm_reason")) if result == ProcedureResult.DISARMED else ""
        print(f"{board.name}: calibration failed: {result.name} {reason!r}")
        print(await format_errors(board.dev))
        return False
    print(f"{board.name}: calibrated in {time.monotonic() - started:.1f} s")
    await board.save()
    return True


def fmt(value):
    if value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.4g}"
    return str(value)


def saved_configs_of_other_nodes(connected_nodes):
    """{label: config} from the newest backup of each node that is not plugged in now."""
    newest = {}
    for path in CONFIG_BACKUP_DIR.glob("node*_*.json"):
        node_text = path.stem[len("node"):].split("_", 1)[0]
        if not node_text.isdigit() or int(node_text) in connected_nodes:
            continue
        node = int(node_text)
        if node not in newest or path.stat().st_mtime > newest[node].stat().st_mtime:
            newest[node] = path
    configs = {}
    for node, path in sorted(newest.items()):
        saved_at = time.strftime("%d %b %H:%M", time.localtime(path.stat().st_mtime))
        label = f"node {node} {settings.NODE_NAMES.get(node, '?')} (saved {saved_at})"
        configs[label] = json.loads(path.read_text())
    return configs


async def report(boards):
    columns = list(MEASURED_PATHS) + list(REPORT_PATHS)
    print()
    print(f"{'ODrive':38}" + "".join(f"{c:>14}" for c in columns))
    paste_lines = []
    for board in boards:
        row = []
        for label, path in {**MEASURED_PATHS, **REPORT_PATHS}.items():
            value = await board.optional(path)
            if label == "L [uH]" and value is not None:
                value *= 1e6
            row.append(fmt(value))
        print(f"{board.name:38}" + "".join(f"{v:>14}" for v in row))
        thresholds = [(path, await board.optional(path)) for path in
                      (settings.SPINOUT_ELECTRICAL_POWER_THRESHOLD_PATH, settings.SPINOUT_MECHANICAL_POWER_THRESHOLD_PATH)]
        paste_lines.append(f"    {board.node}: \"\"\"\n" +
                           "".join(f"odrv.{path} = {fmt(value)}\n" for path, value in thresholds if value is not None) +
                           "\"\"\",")
        errors = await board.dev.read("axis0.active_errors") if board.dev.has_property("axis0.active_errors") else 0
        if errors:
            print(f"    active errors: {ODriveError(errors)!r}")
    print("\nSpinout thresholds on the ODrives now, in odrive_settings.NODE_CONFIG format:")
    print("\n".join(paste_lines))

    CONFIG_BACKUP_DIR.mkdir(exist_ok=True)
    configs = {}
    for board in boards:
        config = await backup_config(board.dev)
        configs[board.name] = config
        path = CONFIG_BACKUP_DIR / f"node{board.node}_{board.serial}.json"
        path.write_text(json.dumps(config, indent=2, default=str))
    print(f"\nFull configs backed up to {CONFIG_BACKUP_DIR}")
    configs.update(saved_configs_of_other_nodes({board.node for board in boards}))

    if len(configs) < 2:
        return
    differing = []
    for path in sorted(set().union(*configs.values())):
        if any(word in path for word in EXPECTED_TO_DIFFER):
            continue
        values = [config.get(path) for config in configs.values()]
        if not all(same_config_value(values[0], v) for v in values[1:]):
            differing.append((path, values))
    if not differing:
        print("All ODrives have the same config (apart from node id and calibration results).")
        return
    print("\nSettings that differ between the ODrives (\"saved\" = from its last backup, not plugged in now):")
    for path, values in differing:
        print(f"  {path}")
        for name, value in zip(configs, values):
            print(f"      {name:38} {fmt(value)}")


async def find_odrives(count):
    """count ODrives, or (count None) every ODrive plugged in: the first within FIND_TIMEOUT, then more as long as
    another one turns up within MORE_ODRIVES_TIMEOUT."""
    try:
        found = await asyncio.wait_for(find_async(count=count or 1, return_type=RuntimeDevice), FIND_TIMEOUT)
    except asyncio.TimeoutError:
        print(f"Did not find {count or 'any'} ODrive(s) within {FIND_TIMEOUT:.0f} s.")
        return []
    while count is None and len(found) < MAX_ODRIVES:
        try:
            found = await asyncio.wait_for(find_async(count=len(found) + 1, return_type=RuntimeDevice),
                                           MORE_ODRIVES_TIMEOUT)
        except asyncio.TimeoutError:
            break
    return list(found)


async def main(args):
    print(f"Looking for {args.count or 'all'} ODrive(s) on USB...")
    found = await find_odrives(args.count)
    if not found:
        return
    boards = [Board(dev) for dev in found]
    for board in boards:
        board.node = settings.NODE_BY_SERIAL.get(board.serial, await board.dev.read(settings.NODE_ID_PATH))
    boards.sort(key=lambda b: b.node)
    for board in boards:
        print(f"found {board.name}, firmware {'.'.join(map(str, board.dev.fw_version))}")
    if args.nodes:
        boards = [b for b in boards if b.node in args.nodes]
        if not boards:
            print(f"None of the found ODrives is node {args.nodes}")
            return

    if not args.report:
        if not args.calibrate_only:
            await asyncio.gather(*(configure(b) for b in boards))
        if not args.no_calibrate:
            if not args.yes:
                await asyncio.to_thread(input, "\nWheels lifted and robot ESP32 off? Enter to calibrate, Ctrl+C to stop. ")
            await asyncio.gather(*(calibrate(b) for b in boards))   # each puts its axis to IDLE if stopped
    await report(boards)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--count", type=int, help="wait for exactly this many ODrives (default: all plugged in)")
    parser.add_argument("--nodes", type=int, nargs="+", help="only these CAN node ids")
    parser.add_argument("--no-calibrate", action="store_true", help="write config and save, no calibration")
    parser.add_argument("--calibrate-only", action="store_true", help="calibrate and save, do not write config")
    parser.add_argument("--report", action="store_true", help="change nothing; table, backup and diff only")
    parser.add_argument("--yes", action="store_true", help="do not ask before calibrating")
    asyncio.run(main(parser.parse_args()))
