"""Record one .rrd per robot_models contract page from its Ideal* reference part, through the Recorder (Recorder.part).

    env -u VIRTUAL_ENV uv run --project /home/bam/data_recorder --extra pages python /home/bam/data_recorder/docs/record_contract_pages.py

Writes /home/bam/data_recorder/reports/media/contract-pages/<contract>.rrd (gitignored: evidence, never history). Each
opens in Rerun on its contract's page: `rerun <file>.rrd`.
"""

from __future__ import annotations

import argparse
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
from robot_msgs.control import ServoCommand

from data_recorder import Recorder

OUT = Path("/home/bam/data_recorder/reports/media/contract-pages")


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


def computer(path: Path, reads: int) -> None:
    desktop = IdealComputer("bam-desktop", cores=12)
    with Recorder.to_file(path, domain="sim", episode="contract-pages") as rec:
        for i in range(reads):
            rec.set_time(float(i))
            rec.part("bam-desktop", COMPUTE, state=desktop.read(), settings=desktop.settings())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--reads", type=int, default=120)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    servo(args.out / "servo.rrd", args.reads)
    camera(args.out / "camera_rgb.rrd", CAMERA_RGB, "rgb", 10)
    camera(args.out / "camera_rgbd.rrd", CAMERA_RGBD, "rgbd", 10)
    camera(args.out / "camera_hyperspectral.rrd", CAMERA_HYPERSPECTRAL, "hyperspectral", 10)
    computer(args.out / "compute.rrd", args.reads)
    for path in sorted(args.out.glob("*.rrd")):
        print(f"{path}  {path.stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
