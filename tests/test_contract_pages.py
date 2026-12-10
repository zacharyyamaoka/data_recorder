"""Contract pages in Rerun: every robot_models contract page (SERVO, the three cameras, COMPUTE) becomes a blueprint, a reading
of robot_models' Ideal* reference parts is logged through the Recorder to an .rrd, and the recording is read back with
Rerun's own reader (rrd_oracle): every page field is an entity, every measured field has data, children are one container
each. The gate is mutation-tested: a recording missing one field's entity is red."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import rerun as rr
import rerun.blueprint as rrb

pytest.importorskip("robot_models")

from robot_models.interfaces import (  # noqa: E402
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    COMPUTE,
    SERVO,
    IdealCamera,
    IdealComputer,
    IdealServo,
)
from robot_models.interfaces.page import Custom, Section  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402
from rrd_oracle import rrd_columns, rrd_verify  # noqa: E402

from data_recorder import Recorder  # noqa: E402
from data_recorder.contract_pages import PagePlan, page_plan  # noqa: E402

DATA_COLUMNS = {"Scalars:scalars", "text", "flag", "names", "Image:buffer", "DepthImage:buffer", "Tensor:data", "BarChart:values",
                "TextDocument:text"}
MISSING = "missing"  # AnyValues(missing=["not measured"]): a field the reader could not measure


def tokens(columns: set[str]) -> set[str]:
    """`rerun rrd print` lists one chunk's columns space-separated: split them (the frozen oracle splits on commas only)."""
    return {token for column in columns for token in column.split()}
READS = 5


def _servo_readings() -> list[dict[str, Any]]:
    servo = IdealServo("hinge")
    out = []
    for i in range(READS):
        command = ServoCommand(name=("hinge",), position=np.array([0.05 * (i + 1)]))
        servo.command(command)
        out.append({"state": servo.read(), "command": command, "settings": servo.settings()})
    return out


def _camera_readings(kind: str) -> list[dict[str, Any]]:
    camera = IdealCamera("front", kind)
    return [{"state": camera.read(), "settings": camera.settings()} for _ in range(READS)]


def _computer_readings() -> list[dict[str, Any]]:
    computer = IdealComputer("bam-desktop")
    return [{"state": computer.read(), "settings": computer.settings()} for _ in range(READS)]


CASES = {
    "servo": ("hinge", SERVO, _servo_readings),
    "camera_rgb": ("front", CAMERA_RGB, lambda: _camera_readings("rgb")),
    "camera_rgbd": ("front", CAMERA_RGBD, lambda: _camera_readings("rgbd")),
    "camera_hyperspectral": ("front", CAMERA_HYPERSPECTRAL, lambda: _camera_readings("hyperspectral")),
    "compute": ("bam-desktop", COMPUTE, _computer_readings),
}


def record(path: Path, part: str, contract: Any, readings: list[dict[str, Any]]) -> PagePlan:
    """Log every reading through the Recorder (the only rr.log is in its sinks); the last reading's plan."""
    with Recorder.to_file(path, domain="sim", episode="contract-pages") as rec:
        for i, reading in enumerate(readings):
            rec.set_time(float(i))
            rec.part(part, contract, **reading)
    return page_plan(part, contract, domain="sim", **readings[-1])


def missing_fields(plan: PagePlan, columns: dict[str, set[str]]) -> list[str]:
    """Each page field with an entity the recording lacks."""
    return [f"{where}: {entity}" for where, entities in plan.fields for entity in entities if entity not in columns]


def _containers(container: Any) -> list[Any]:
    found = [container]
    for child in getattr(container, "contents", None) or ():
        if isinstance(child, rrb.Container):
            found += _containers(child)
    return found


def _views(container: Any) -> list[Any]:
    views = []
    for child in getattr(container, "contents", None) or ():
        views += _views(child) if isinstance(child, rrb.Container) else [child]
    return views


@pytest.mark.parametrize("case", sorted(CASES))
def test_every_page_field_is_an_entity_in_the_recording(case: str, tmp_path: Path) -> None:
    part, contract, readings = CASES[case]
    readings = readings()
    path = tmp_path / f"{case}.rrd"
    plan = record(path, part, contract, readings)
    rrd_verify(path)
    columns = rrd_columns(path)

    assert plan.fields, f"{case}: the page bound no field"
    assert missing_fields(plan, columns) == []

    # every field the last reading measured has value rows; every field it did not has the "not measured" marker
    last = {entity: archetype for entity, archetype, _ in plan.records}
    for where, entities in plan.fields:
        for entity in entities:
            found = tokens(columns[entity])
            if isinstance(last[entity], rr.AnyValues) and MISSING in str(last[entity].as_component_batches()[0].component_descriptor()):
                assert MISSING in found, (where, entity, found)
            else:
                assert found & DATA_COLUMNS, (where, entity, found)


@pytest.mark.parametrize("case", sorted(CASES))
def test_zero_dead_views(case: str) -> None:
    """Every view's origin (and every listed content) is an entity the plan logs or describes."""
    part, contract, readings = CASES[case]
    plan = page_plan(part, contract, domain="sim", **readings()[-1])
    logged = {entity for entity, _, _ in plan.records}
    for view in _views(plan.container):
        targets = [line.removeprefix("+ ") for line in (view.contents if isinstance(view.contents, list) else [])]
        targets = targets or [str(view.origin)]
        for target in targets:
            assert target in logged, (view.name, target)


def test_children_are_one_container_each() -> None:
    part, contract, readings = CASES["compute"]
    plan = page_plan(part, contract, domain="sim", **readings()[-1])
    names = {container.name for container in _containers(plan.container)}
    children = dict(plan.children)
    assert children == {"GPUs / GPUs": ("Ideal GPU",), "Fans / Fans": ("CPU fan", "case fan"),
                        "Disks / Disks": ("/dev/ideal0",), "Network / Interfaces": ("eth0",), "USB / USB buses": ("usb1", "usb2")}
    for items in children.values():
        for item in items:
            assert item in names
            assert sum(1 for c in _containers(plan.container) if c.name == item) == 1
    # the computer's GPU fields sit under its child, named by the item's name_field
    entities = [e for _, es in plan.fields for e in es]
    assert "/parts/bam-desktop/state/gpus/Ideal_GPU/load/sim" in entities
    assert "/parts/bam-desktop/state/fans/case_fan/rpm/sim" in entities


def test_a_missing_entity_is_red(tmp_path: Path) -> None:
    """The gate can fail: drop one field's records from the recording and `missing_fields` names it."""
    part, contract, readings = CASES["servo"]
    reading = readings()[-1]
    plan = page_plan(part, contract, domain="sim", **reading)
    dropped = "/parts/hinge/state/velocity/hinge/sim"
    stream = rr.RecordingStream("data_recorder")
    stream.save(tmp_path / "planted.rrd")
    for entity, archetype, static in plan.records:
        if entity != dropped:
            stream.log(entity, archetype, static=static)
    stream.flush()
    del stream
    problems = missing_fields(plan, rrd_columns(tmp_path / "planted.rrd"))
    assert problems and all(dropped in p for p in problems), problems


def test_angles_show_in_degrees_and_units_in_titles() -> None:
    part, contract, readings = CASES["servo"]
    reading = readings()[-1]
    plan = page_plan(part, contract, domain="sim", **reading)
    scalars = {entity: archetype for entity, archetype, static in plan.records if isinstance(archetype, rr.Scalars)}
    position = scalars["/parts/hinge/state/position/hinge/sim"]
    value = float(position.scalars.as_arrow_array().to_pylist()[0])
    assert value == pytest.approx(math.degrees(float(reading["state"].position[0])))
    titles = {view.name for view in _views(plan.container)}
    assert "Motion [deg, deg/s]" in {str(t) for t in titles}, titles


def test_link_is_a_cross_link_card_not_a_merge() -> None:
    part, contract, readings = CASES["servo"]
    plan = page_plan(part, contract, domain="sim", **readings()[-1])
    cards = [a for e, a, _ in plan.records if isinstance(a, rr.TextDocument) and "/pages/State/Joint/" in e]
    assert len(cards) == 1
    text = cards[0].text.as_arrow_array().to_pylist()[0]
    assert "joint `hinge`" in text and "/positions/hinge" in text


def test_forms_are_read_only_dataframes_and_custom_is_skipped() -> None:
    part, contract, readings = CASES["servo"]
    page = SERVO.page.add(Section("Gimbal", (Custom(title="Pad", plugin="obsbot.gimbal_pad"),)))
    plan = page_plan(part, contract, page=page, domain="sim", **readings()[-1])
    frames = [v for v in _views(plan.container) if isinstance(v, rrb.DataframeView)]
    assert {str(v.name) for v in frames} == {"Send a command · latest, read-only (SI)", "Settings · latest, read-only (SI)"}
    assert plan.skipped == ["Gimbal / Pad (obsbot.gimbal_pad)"]


def test_a_part_without_its_messages_still_lays_out_every_field() -> None:
    """Nothing read yet: the page still binds every field (described, no data)."""
    plan = page_plan("bam-desktop", COMPUTE, domain="sim")
    assert plan.fields and all(entities for _, entities in plan.fields)
    markers = [archetype for _, archetype, _ in plan.records if not isinstance(archetype, rr.TextDocument)]
    assert markers and all(isinstance(a, rr.AnyValues) and "missing" in str(a.as_component_batches()[0].component_descriptor())
                           for a in markers)


def test_an_unmeasured_field_is_marked_not_zero(tmp_path: Path) -> None:
    """IdealServo reports no temperature: the entity exists, carries "not measured", and has no Scalars at all."""
    part, contract, readings = CASES["servo"]
    record(tmp_path / "servo.rrd", part, contract, readings())
    found = tokens(rrd_columns(tmp_path / "servo.rrd")["/parts/hinge/state/temperature/hinge/sim"])
    assert MISSING in found and "Scalars:scalars" not in found, found
