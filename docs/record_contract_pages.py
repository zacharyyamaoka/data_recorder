"""Record one .rrd per robot_models contract page from its Ideal* reference part, through the Recorder (Recorder.part).

    env -u VIRTUAL_ENV uv run --project /home/bam/data_recorder --extra pages python /home/bam/data_recorder/docs/record_contract_pages.py

Writes /home/bam/data_recorder/reports/media/contract-pages/<contract>.rrd (gitignored: evidence, never history). Each
opens in Rerun on its contract's page: `rerun <file>.rrd`.

compute.rrd holds the computer AND each of its parts, a tab per part (COMPUTE, CPU, MEMORY, GPU, FAN, DISK,
NETWORK_INTERFACE): a real recording of bam-GPU played back through driver_computer's `Replay` when driver_computer imports
(its src on PYTHONPATH; psutil is only needed for a live read), else robot_models' Ideal* parts.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from robot_models.interfaces import (
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    COMPUTE,
    SERVO,
    IdealCamera,
    IdealComputer,
    IdealServo,
)
from robot_models.interfaces.computer_parts import COMPUTER_PARTS
from robot_models.interfaces.ideal import IdealCpu, IdealDisk, IdealFan, IdealGpu, IdealMemory, IdealNetworkInterface
from robot_msgs.control import ServoCommand

from data_recorder import Recorder

OUT = Path("/home/bam/data_recorder/reports/media/contract-pages")
# WHY two fixtures: the drives' recording (bam-gpu-parts) was taken on a boot whose board fans were not read; the fans come
# from the same machine's earlier recording (with-fans). Both are bam-GPU, read by driver_computer.
FIXTURES = Path("/home/bam/driver_computer/.claude/worktrees/computer-parts/tests/fixtures")


def servo(path: Path, reads: int) -> None:
    hinge = IdealServo("hinge", max_velocity=4.0)
    with Recorder.to_file(path, domain="sim", episode="contract-pages") as rec:
        for i in range(reads * 5):  # one command per servo period (IdealServo's velocity is its last step)
            t = i * hinge.period_s
            command = ServoCommand(name=("hinge",), position=np.array([np.radians(40.0) * np.sin(2 * np.pi * 0.25 * t)]))
            hinge.command(command)
            rec.set_time(t)
            rec.part("hinge", SERVO, state=hinge.read(), command=command, settings=hinge.settings())


def camera(path: Path, contract: object, kind: str, reads: int) -> None:
    front = IdealCamera("front", kind, width=160, height=120, bands=32)
    with Recorder.to_file(path, domain="sim", episode="contract-pages") as rec:
        for i in range(reads):
            rec.set_time(i / 30.0)
            rec.part("front", contract, state=front.read(), settings=front.settings())


def recorded_computer() -> list[tuple[str, object, object]] | None:
    """(name, contract, part) for bam-GPU and every part of it, each on its own replay of the recording; None without
    driver_computer."""
    try:
        from driver_computer import Replay, open_part, parts_in
    except ImportError:
        return None
    parts = []
    for fixture, keys in (("snapshot-bam-gpu-parts.json", None), ("snapshot-with-fans.json", {"fan"})):
        snapshots = json.loads((FIXTURES / fixture).read_text())
        for found in parts_in(snapshots[0], name="bam-GPU"):
            if keys is None or found.contract.key in keys:
                # WHY a replay per part: parts on one shared reader each advance it, so a part would skip snapshots
                part = open_part(found.address, Replay(snapshots), name=found.name)
                parts.append((found.name, found.contract, part))
    return parts


def ideal_computer() -> list[tuple[str, object, object]]:
    makes = {"cpu": lambda: IdealCpu("Ideal CPU", cores=12), "memory": IdealMemory, "gpu": IdealGpu, "fan": IdealFan,
             "disk": IdealDisk, "network_interface": IdealNetworkInterface}
    parts = [("bam-desktop", COMPUTE, IdealComputer("bam-desktop"))]
    return parts + [(part.name, COMPUTER_PARTS[key], part) for key, make in makes.items() for part in (make(),)]


def computer(path: Path, reads: int) -> str:
    """The computer and each of its parts, a tab per part, in one recording; which source it used."""
    parts = recorded_computer()
    source, domain = ("driver_computer replay of bam-GPU", "real") if parts else ("robot_models Ideal* parts", "sim")
    parts = parts or ideal_computer()
    with Recorder.to_file(path, domain=domain, episode="contract-pages") as rec:
        for i in range(reads):
            rec.set_time(float(i))
            for name, contract, part in parts:
                rec.part(name, contract, state=part.read(), settings=part.settings())
    return f"{source}: {', '.join(f'{contract.key} {name}' for name, contract, _ in parts)}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--reads", type=int, default=120)
    parser.add_argument("--only", choices=("servo", "cameras", "compute"), help="record just this one")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.only in (None, "servo"):
        servo(args.out / "servo.rrd", args.reads)
    if args.only in (None, "cameras"):
        camera(args.out / "camera_rgb.rrd", CAMERA_RGB, "rgb", 10)
        camera(args.out / "camera_rgbd.rrd", CAMERA_RGBD, "rgbd", 10)
        camera(args.out / "camera_hyperspectral.rrd", CAMERA_HYPERSPECTRAL, "hyperspectral", 10)
    if args.only in (None, "compute"):
        print(computer(args.out / "compute.rrd", args.reads))
    for path in sorted(args.out.glob("*.rrd")):
        print(f"{path}  {path.stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
