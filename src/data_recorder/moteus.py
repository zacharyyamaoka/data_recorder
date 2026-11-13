"""moteus' fault register, split into real faults and limiter flags.

WHY (2026-11-13): moteus reports two different things in register 0x00f. A code in 32-50, or any code while the board is in
mode 1, is a FAULT: the board stopped. A code in 96-105 while the board is in an active mode is a LIMITER flag: the board is
still running, and the value says which cap it is riding (102 = kLimitMaxTorque, every homing seek into a hard stop). The rig's
own code draws the line here (bam_rack_twin.hardware.board.FAULT_CODES = range(32, 51); power_on_check.py's LIMITER lines);
the names are the firmware's error.h, copied from moteus_servo.diagnostics.FAULT_NAMES. Treating a limiter as a fault fired
an ERROR and a dump on every seek in the first real replay (wrist_home_v1_182448: 55 ticks of code 102, mode 10).
"""

from __future__ import annotations

from typing import Any

FAULT_CODES = range(32, 51)
MODE_FAULT = 1
LIMIT_NAMES = {
    96: "kLimitMaxVelocity",
    97: "kLimitMaxPower",
    98: "kLimitMaxSystemVoltage",
    99: "kLimitMaxCurrent",
    100: "kLimitMaxFetTemperature",
    101: "kLimitMaxMotorTemperature",
    102: "kLimitMaxTorque",
    103: "kLimitMinTorque",
    104: "kLimitFluxBraking",
    105: "kLimitFieldWeakening",
}


def split_fault(code: Any, mode: Any = None) -> tuple[float | None, float | None]:
    """`(fault, limit)` for one board reading; each is 0 when not active and None when the reading has no code.

    A code in 32-50, or any non-zero code in mode 1, is a fault. 96-105 in another mode is a limiter flag. Any other non-zero
    code counts as a fault: an unknown number should be looked at, not hidden."""
    if code is None:
        return None, None
    code = float(code)
    if code == 0:
        return 0.0, 0.0
    in_fault_mode = mode is not None and int(mode) == MODE_FAULT
    if not in_fault_mode and int(code) in LIMIT_NAMES and int(code) not in FAULT_CODES:
        return 0.0, code
    return code, 0.0


def limit_name(code: Any) -> str:
    try:
        return LIMIT_NAMES.get(int(code), "")
    except (TypeError, ValueError):
        return ""
