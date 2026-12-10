"""A robot_models contract's page as a Rerun blueprint, and a reading of its messages as the records that blueprint shows.

    from robot_models.interfaces import COMPUTE, IdealComputer
    from robot_models.interfaces.computer_parts import GPU
    from robot_models.interfaces.ideal import IdealGpu
    from data_recorder import Recorder

    computer, gpu = IdealComputer("bam-desktop"), IdealGpu("RTX 4080 SUPER")
    with Recorder.to_file("computer.rrd", domain="sim") as rec:
        for _ in range(20):
            rec.part("bam-desktop", COMPUTE, state=computer.read(), settings=computer.settings())
            rec.part("RTX 4080 SUPER", GPU, state=gpu.read(), settings=gpu.settings())

Every part is its own tab, a computer's own parts too (robot_models `interfaces.computer_parts`: CPU, MEMORY, GPU, FAN,
DISK, NETWORK_INTERFACE): a GPU is logged as a servo is, with its contract's page, never as a sub-page of the computer.
WHY (Zach, 2026-12-10): "the computer is a part just like any of the other parts. and really the computer also has its sub
parts, RAM, GPU, etc each of these are actually their own Part. with their own page and everything". Which computer holds
which GPU is RobotDx's connection tree, never a page's.

`Recorder.part` logs through the recorder's sinks; this module only builds archetypes and blueprint containers (it never
calls `rr.log`). `page_plan` is the pure core: one walk of the page gives both the records and the views, so every view
names an entity a reading fills (zero dead views) and every page field becomes an entity.

WHY here, in the data recorder's Rerun backend (robot_models PEP 0007, Zach 2026-12-10: "describe the page, don't draw it";
Zach 2026-12-04: "you should never call rr.log though directly we should always we using our own datarecorder component"):
robot_models stays numpy-only, so it cannot draw; robot_msgs may not import robot_models; like_keras' `rerun_view` is the
recorder backend of a domain-free package that imports no `robot_*` outside its adapter (like_keras CONTRACT §15 A61). The
data recorder already is the robot's Rerun backend, pins rerun-sdk 0.40.0 through robot-msgs[rerun], and reads robot
messages, so a contract page is one more thing it lays out. robot_models is an extra here (`pages`), never a dependency.

One generic renderer, one rule per panel kind, nothing per part:

| panel | Rerun view | entities (`/parts/<part>/<source>/<field path>[/<element>]/<domain>`) |
|---|---|---|
| `Plot` | `TimeSeriesView`, unit in the title | `Scalars` per field; an array is one series per element |
| `Values` | `TextDocumentView` of a markdown card | each field's own entity (`Scalars` or `AnyValues`) + the card at `/parts/<part>/pages/...` |
| `Stream` image / depth | `Spatial2DView` | `Image` / `DepthImage` (16UC1 is mm, 32FC1 m, as ROS) |
| `Stream` spectral | `TensorView` of the cube + `BarChartView` of the mean spectrum | `Tensor` (line, pixel, band) + `BarChart` |
| `Link` | `TextDocumentView`: the joint's name and its data-recorder/1 path | the field (`AnyValues`) + a card |
| `SettingsForm`, `CommandForm` | read-only `DataframeView` of the latest message | every leaf of the message |
| `Custom` | skipped: a part's own plugin draws it, and Rerun has none | none |

WHY read-only forms: Rerun is a viewer; it cannot send a command or a configure back to a part. RobotDx owns the forms.

Element names of an array field come from a same-length tuple of names on the same message: first the plural of the
field's own stem (`filesystem_used` is named by `filesystems`), then the message's `name` tuple (a servo's joints), else
the index (`load_average`, a CPU's `load` per core). A tuple of str (`filesystems`, a disk's `mountpoints`) is one entity,
`AnyValues(names=[...])`, shown in a card joined by commas. A field the reader could not measure (None) is still an entity: it gets
`AnyValues(missing=["not measured"])` for that reading (`"not set"` in a command or settings message), never a made-up 0;
a NaN target gets `missing=["nan"]`. Labels and units live in the blueprint (legends, titles) and the cards, not the data.

Units: stored SI (robot_models' page unit); converted at this display edge by `DISPLAY_UNITS`: angles to degrees (Zach's
rule), bytes to GiB, rates to MiB/s and Mbit/s, Hz to GHz. Anything else is shown as stored.
"""

from __future__ import annotations

import dataclasses
import math
import types
import typing
from collections.abc import Mapping
from datetime import datetime, timezone
from dataclasses import dataclass, field
from typing import Any

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from data_recorder.schema import TIMELINE_T, path_part

PARTS_ROOT = "/parts"

DISPLAY_UNITS: dict[str, tuple[str, float]] = {
    "rad": ("deg", 180.0 / math.pi),
    "rad/s": ("deg/s", 180.0 / math.pi),
    "B": ("GiB", 1.0 / 2**30),
    "B/s": ("MiB/s", 1.0 / 2**20),
    "Hz": ("GHz", 1e-9),
    "bit/s": ("Mbit/s", 1e-6),
    "1": ("", 1.0),  # a count (the load average): no unit to read
}
"""Stored unit -> (display unit, scale). A unit not here is shown as stored."""

# WHY a fixed palette per plot: Rerun colours a series by a hash of its entity path, so two series of one plot can share a
# colour (a network interface's receive and send came out the same olive). Tableau 10, in order, cycled past ten series.
SERIES_COLORS = ((78, 121, 167), (242, 142, 43), (225, 87, 89), (118, 183, 178), (89, 161, 79), (237, 201, 72),
                 (176, 122, 161), (255, 157, 167), (156, 117, 95), (186, 176, 172))

_COLOR_MODELS = {"rgb8": "RGB", "rgba8": "RGBA", "bgr8": "BGR", "bgra8": "BGRA", "32FC3": "RGB", "32FC4": "RGBA", "8UC3": "RGB"}


def display_unit(unit: str) -> tuple[str, float]:
    """(the unit a person reads, the factor from the stored value to it)."""
    return DISPLAY_UNITS.get(unit, (unit, 1.0))


def part_root(part: str) -> str:
    return f"{PARTS_ROOT}/{path_part(part)}"


@dataclass(frozen=True)
class Leaf:
    """One page field (or one element of an array field) bound to one entity."""

    entity: str
    field: str  # the dotted path on its message
    label: str
    unit: str  # display unit
    kind: str  # "scalar" | "text"
    value: Any  # in the display unit; None when not measured
    component: str = "Scalars:scalars"  # the column its values land in ("text", "flag", "names" for AnyValues)


@dataclass
class PagePlan:
    """What one reading of one part puts in a recording, and the view that shows it.

    `records`: (entity, archetype, static). `fields`: (page field as "section / panel / path", entities) for every field a
    panel names, so a test can hold each to the recording. `skipped`: Custom panels."""

    container: Any
    records: list[tuple[str, Any, bool]] = field(default_factory=list)
    fields: list[tuple[str, tuple[str, ...]]] = field(default_factory=list)
    skipped: list[str] = field(default_factory=list)

    @property
    def layout_key(self) -> tuple[Any, ...]:
        """What the blueprint depends on: a new element (a core, a filesystem) re-sends it."""
        return tuple(entities for _, entities in self.fields)


# ---------------------------------------------------------------------------------------------------- types and values


def _unwrap(annotation: Any) -> Any:
    if typing.get_origin(annotation) in (typing.Union, types.UnionType):
        kept = [a for a in typing.get_args(annotation) if a is not type(None)]
        if len(kept) == 1:
            return kept[0]
    return annotation


def _item_type(annotation: Any) -> Any | None:
    args = typing.get_args(annotation)
    if typing.get_origin(annotation) is tuple and len(args) == 2 and args[1] is Ellipsis:
        return args[0]
    return None


def _kind(annotation: Any) -> str:
    """"scalar" (a number), "array" (numbers), or "text" (anything a person reads: str, bool, names)."""
    if annotation in (float, int):
        return "scalar"
    if annotation is np.ndarray or _item_type(annotation) in (float, int):
        return "array"
    return "text"


def _value(message: Any, path: str) -> Any:
    for part in path.split(".") if path else ():
        if message is None:
            return None
        message = getattr(message, part, None)
    return message


def _segments(path: str) -> str:
    return "/".join(path_part(part) for part in path.split(".")) if path else "frame"


_PREFIXES = ((1e-9, "n"), (1e-6, "µ"), (1e-3, "m"))
_PREFIXED = ("m", "s")  # WHY only these: a wavelength (4e-07 m) and a clock offset (2e-06 s) read as 400 nm and 2 µs


def _duration(seconds: float) -> str:
    minutes, hours, days = seconds / 60.0, seconds / 3600.0, seconds / 86400.0
    return f"{days:.1f} d" if days >= 1 else f"{hours:.1f} h" if hours >= 1 else f"{minutes:.1f} min"


def _format(value: Any, unit: str) -> str:
    if value is None:
        return "not measured"
    if isinstance(value, float):
        # WHY no exponent above 10 000: "1.104e+04 GiB" is a number a person has to decode; "11,040 GiB" is not.
        text = f"{value:,.0f}" if 1e4 <= abs(value) < 1e15 else f"{value:.4g}"
        # WHY: "%.4g" of a unix stamp (1.797e+09 s) or an uptime (1.81e+04 s) hides the value a person reads; show the
        # instant (UTC) and the duration, the stored seconds beside the duration.
        if unit == "s" and value >= 1e9:
            return datetime.fromtimestamp(value, tz=timezone.utc).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3] + " UTC"
        if unit == "s" and value >= 60.0:
            return f"{value:.0f} s ({_duration(value)})"
        if unit in _PREFIXED and value != 0 and abs(value) < 1.0:
            factor, prefix = next(((f, p) for f, p in reversed(_PREFIXES) if abs(value) >= f), _PREFIXES[0])
            return f"{value / factor:.4g} {prefix}{unit}"
    elif isinstance(value, (tuple, list)):
        return ", ".join(str(v) for v in value) or "(none)"
    else:
        text = str(value)
    return f"{text} {unit}".strip()


def _element_names(message: Any, path: str, count: int | None) -> tuple[str, ...] | None:
    """The names of an array field's elements, from a same-length tuple of str on the message that holds it: the plural of
    the field's stem first (`filesystem_used` -> `filesystems`), then `name` (a servo's joints); None when neither fits
    (the caller numbers them). `count` None (the field holds None) takes the candidate's own length.

    WHY the stem rule: a computer's per-filesystem arrays sit beside the mount points that name them; naming them by index
    would make "used · 1" a person has to look up. WHY only a stem match and never "any tuple of that length": the load
    average has 3 values, and a machine with 3 filesystems must not name them by mount point."""
    head, _, leaf = path.rpartition(".")
    holder = _value(message, head) if head else message
    if holder is None:
        return None
    stem = leaf.split("_", 1)[0]
    for candidate in (f"{stem}s" if "_" in leaf else None, "name"):
        names = getattr(holder, candidate, None) if candidate else None
        if isinstance(names, tuple) and names and all(isinstance(n, str) for n in names) and count in (None, len(names)):
            return names
    return None


def _leaves(message: Any, root_type: type, path: str, unit: str, label: str, base: str, domain: str) -> list[Leaf]:
    """The entities one field becomes: one per element for an array, else one."""
    from robot_models.interfaces.page import resolve  # noqa: PLC0415  WHY lazy: robot_models is the `pages` extra

    kind = _kind(resolve(root_type, path))
    shown_unit, scale = display_unit(unit)
    value = _value(message, path)
    entity = f"{base}/{_segments(path)}"
    if kind == "scalar":
        number = None if value is None else float(value) * scale
        return [Leaf(f"{entity}/{path_part(domain)}", path, label, shown_unit, "scalar", number)]
    if kind == "array":
        array = None if value is None else np.asarray(value, dtype=float).reshape(-1) * scale
        names = _element_names(message, path, None if array is None else len(array))
        count = len(array) if array is not None else len(names or ())
        if count == 0:
            return [Leaf(f"{entity}/{path_part(domain)}", path, label, shown_unit, "scalar", None)]
        element_names = names or tuple(str(i) for i in range(count))
        return [Leaf(f"{entity}/{path_part(element)}/{path_part(domain)}", path, f"{label} · {element}", shown_unit, "scalar",
                     None if array is None else float(array[i]))
                for i, element in enumerate(element_names)]
    annotation = resolve(root_type, path)
    component = "flag" if annotation is bool else "names" if _item_type(annotation) is str else "text"
    if isinstance(value, tuple):
        value = [str(v) for v in value]
    elif value is not None and not isinstance(value, (str, bool)):
        value = str(value)
    return [Leaf(f"{entity}/{path_part(domain)}", path, label, shown_unit, "text", value, component)]


def _message_paths(message_type: type, prefix: str = "") -> list[str]:
    """Every leaf field of a message type, dotted (`header.stamp`); mappings (`header.meta`) are left out."""
    paths: list[str] = []
    hints = typing.get_type_hints(message_type)
    for f in dataclasses.fields(message_type):
        annotation = _unwrap(hints[f.name])
        path = f"{prefix}{f.name}"
        if isinstance(annotation, type) and dataclasses.is_dataclass(annotation):
            paths += _message_paths(annotation, f"{path}.")
        elif typing.get_origin(annotation) in (Mapping, dict) or annotation in (dict, Mapping):
            continue
        elif _item_type(annotation) is not None and dataclasses.is_dataclass(_item_type(annotation)):
            continue  # a tuple of messages is never one form field
        else:
            paths.append(path)
    return paths


# ---------------------------------------------------------------------------------------------------- the walk

_Root = tuple[Any, "type | None", str]  # (the message or None, its type, the entity path its fields go under)


class _Walk:
    def __init__(self, domain: str) -> None:
        self.domain = domain
        self.plan = PagePlan(container=None)
        self._bound: set[str] = set()

    def bind(self, leaves: list[Leaf], where: str, source: str) -> None:
        self.plan.fields.append((where, tuple(leaf.entity for leaf in leaves)))
        for leaf in leaves:
            if leaf.entity in self._bound:
                continue  # a field on two panels (a Plot and a Values) is one entity, logged once
            self._bound.add(leaf.entity)
            if leaf.value is None:
                # WHY a marker, never a made-up 0: a field the reader could not measure is still an entity, and says so.
                # "not measured" on a reading, "not set" on a command or settings message (None there means "leave as is").
                marker = "not measured" if source == "state" else "not set"
                self.plan.records.append((leaf.entity, rr.AnyValues(missing=[marker]), False))
            elif leaf.kind == "scalar" and not math.isfinite(leaf.value):
                self.plan.records.append((leaf.entity, rr.AnyValues(missing=[repr(leaf.value)]), False))  # NaN: "no target"
            elif leaf.kind == "scalar":
                self.plan.records.append((leaf.entity, rr.Scalars(leaf.value), False))
            else:
                # WHY one component name per value type: Rerun fixes a component's Arrow type by its name on first use, so a
                # bool logged as `text` after a str would be refused. WHY a one-item list: AnyValues reads a bare str as a
                # sequence, so "" (an empty frame_id) would be dropped as an empty batch.
                value = [leaf.value] if isinstance(leaf.value, (str, bool)) else leaf.value
                self.plan.records.append((leaf.entity, rr.AnyValues(**{leaf.component: value}), False))

    def card(self, entity: str, markdown: str) -> None:
        self.plan.records.append((entity, rr.TextDocument(markdown, media_type=rr.MediaType.MARKDOWN), False))

    def page(self, page: Any, roots: Mapping[str, _Root], card_base: str, name: str) -> Any:
        sections = [self.section(section, roots, f"{card_base}/{path_part(section.title)}") for section in page.sections]
        if len(sections) == 1:
            only = sections[0]
            only.name = name
            return only
        return rrb.Tabs(*sections, name=name)

    def section(self, section: Any, roots: Mapping[str, _Root], card_base: str) -> Any:
        views = []
        for panel in section.panels:
            view = self.panel(panel, roots, f"{card_base}/{path_part(panel.title)}", f"{section.title} / {panel.title}")
            if view is not None:
                views.append(view)
        if not views:
            views = [rrb.TextDocumentView(origin=f"{card_base}/{path_part(self.domain)}", name=section.title)]
            self.card(f"{card_base}/{path_part(self.domain)}", f"*{section.title}: nothing Rerun can show here.*")
        if len(views) > 2:
            return rrb.Grid(*views, name=section.title)
        return rrb.Vertical(*views, name=section.title)

    def panel(self, panel: Any, roots: Mapping[str, _Root], card_base: str, where: str) -> Any:
        from robot_models.interfaces import page as pages  # noqa: PLC0415

        if isinstance(panel, pages.Custom):
            # WHY skipped: a part's own viewer plugin draws it (the OBSBOT gimbal pad); the standard panels still show.
            self.plan.skipped.append(f"{where} ({panel.plugin})")
            return None
        message, message_type, base = roots.get(panel.source, (None, None, ""))
        if message_type is None:
            return None  # page_problems reports a panel whose source the contract lacks; nothing to bind here
        card = f"{card_base}/{path_part(self.domain)}"

        if isinstance(panel, pages.Plot):
            leaves = []
            for f in panel.fields:
                bound = _leaves(message, message_type, f.path, f.unit, f.label, base, self.domain)
                self.bind(bound, f"{where} / {f.path}", panel.source)
                leaves += bound
            units = ", ".join(u for u in dict.fromkeys(display_unit(f.unit)[0] for f in panel.fields) if u)
            return rrb.TimeSeriesView(origin=PARTS_ROOT, contents=[f"+ {leaf.entity}" for leaf in leaves],
                                      name=f"{panel.title} [{units}]" if units else panel.title,
                                      overrides={leaf.entity: rr.SeriesLines(names=[f"{leaf.label} [{leaf.unit}]" if leaf.unit else leaf.label],
                                                                             colors=[SERIES_COLORS[i % len(SERIES_COLORS)]])
                                                 for i, leaf in enumerate(leaves)})

        if isinstance(panel, pages.Values):
            rows = ["| field | value |", "|---|---|"]
            for f in panel.fields:
                bound = _leaves(message, message_type, f.path, f.unit, f.label, base, self.domain)
                self.bind(bound, f"{where} / {f.path}", panel.source)
                rows += [f"| {leaf.label} | {_format(leaf.value, leaf.unit)} |" for leaf in bound]
            self.card(card, f"### {panel.title}\n\n" + "\n".join(rows))
            return rrb.TextDocumentView(origin=card, name=panel.title)

        if isinstance(panel, pages.Stream):
            return self.stream(panel, message, base, where)

        if isinstance(panel, pages.Link):
            bound = _leaves(message, message_type, panel.field, "", panel.title, base, self.domain)
            self.bind(bound, f"{where} / {panel.field}", panel.source)
            names = bound[0].value if bound and bound[0].value is not None else []
            names = [names] if isinstance(names, str) else list(names)
            lines = [f"- **{name}** is {panel.to} `{name}` of the kinematic tree: data-recorder/1 "
                     f"[`/positions/{path_part(name)}`](recording:///positions/{path_part(name)})" for name in names]
            # WHY a link and never a merge (robot_models PEP 0007): the connection tree and the kinematic tree stay apart.
            self.card(card, f"### {panel.title}\n\n" + ("\n".join(lines) or f"*no {panel.to} named*")
                      + "\n\n*A cross-link to the kinematic tree; the two trees stay apart.*")
            return rrb.TextDocumentView(origin=card, name=panel.title)

        if isinstance(panel, (pages.SettingsForm, pages.CommandForm)):
            paths = [f.path for f in panel.fields] or _message_paths(message_type)
            units = {f.path: f.unit for f in panel.fields}
            leaves = []
            for path in paths:
                bound = _leaves(message, message_type, path, units.get(path, ""), path.replace("_", " "), base, self.domain)
                self.bind(bound, f"{where} / {path}", panel.source)
                leaves += bound
            # WHY read-only: Rerun cannot send a command or a configure back to a part; RobotDx's forms do. Each row is
            # filled with the latest value of every field (apply_latest_at) and the view follows the newest row.
            query = rrb.archetypes.DataframeQuery(timeline=TIMELINE_T, apply_latest_at=True, auto_scroll=True)
            return rrb.DataframeView(origin=base, contents=[f"+ {leaf.entity}" for leaf in leaves], query=query,
                                     name=f"{panel.title} · latest, read-only (SI)")

        self.plan.skipped.append(f"{where} ({type(panel).__name__}: no Rerun rule)")
        return None

    def stream(self, panel: Any, message: Any, base: str, where: str) -> Any:
        frame = _value(message, panel.field)
        entity = f"{base}/{_segments(panel.field)}"
        if panel.show == "spectral":
            cube, mean = f"{entity}/cube/{path_part(self.domain)}", f"{entity}/mean_spectrum/{path_part(self.domain)}"
            self.plan.fields.append((f"{where} / {panel.field or '(frame)'}", (cube, mean)))
            name = panel.title
            if frame is not None:
                data = np.asarray(frame.data)
                wavelengths_nm = np.asarray(frame.wavelengths) * 1e9
                self.plan.records.append((cube, rr.Tensor(data, dim_names=["line", "pixel", "band"]), False))
                self.plan.records.append((mean, rr.BarChart(data.reshape(-1, data.shape[-1]).mean(axis=0),
                                                            abscissa=wavelengths_nm), False))
                name = f"{panel.title} · {wavelengths_nm[0]:.0f}–{wavelengths_nm[-1]:.0f} nm, {data.shape[-1]} bands"
            # WHY a tensor and a bar chart: Rerun has no spectral view; the TensorView slices the cube band by band, and the
            # mean spectrum (x = wavelength, nm) shows its shape. No false colour is invented.
            return rrb.Horizontal(rrb.TensorView(origin=cube, name=f"{name} (cube: slice by band)"),
                                  rrb.BarChartView(origin=mean, name="mean spectrum [x: nm]"), name=panel.title)
        image = f"{entity}/{path_part(self.domain)}"
        self.plan.fields.append((f"{where} / {panel.field or '(frame)'}", (image,)))
        if frame is not None:
            data = np.asarray(frame.data)
            if panel.show == "depth":
                meter = 1000.0 if frame.encoding == "16UC1" else 1.0  # ROS: 16UC1 is mm, 32FC1 m
                self.plan.records.append((image, rr.DepthImage(data, meter=meter), False))
            else:
                model = _COLOR_MODELS.get(frame.encoding, "L" if data.ndim == 2 else "RGB")
                self.plan.records.append((image, rr.Image(data, color_model=model), False))
        return rrb.Spatial2DView(origin=image, name=panel.title)


def page_plan(part: str, contract: Any, *, state: Any = None, command: Any = None, settings: Any = None,
              page: Any = None, domain: str = "real") -> PagePlan:
    """The records one reading of `part` (a `contract` part) puts in a recording and the container that shows them.

    `page` defaults to `contract.page`; a part's own page (`contract.page.add(...)`) goes here. Any message may be None
    (not read yet): its fields are still entities, described, with no data."""
    page = contract.page if page is None else page
    if page is None:
        raise ValueError(f"{contract.key} has no page (robot_models PEP 0007): nothing to lay out")
    root = part_root(part)
    roots = {"state": (state, contract.read_type, f"{root}/state"), "command": (command, contract.command_type, f"{root}/command"),
             "settings": (settings, contract.settings_type, f"{root}/settings")}
    walk = _Walk(domain)
    walk.plan.container = walk.page(page, roots, f"{root}/pages", f"{part} · {page.title}")
    return walk.plan


def parts_blueprint(containers: list[Any], cell: Any = None) -> Any:
    """One blueprint: a tab per part (and the cell's own layout first, when the recording has one)."""
    tabs = ([cell.root_container] if cell is not None and getattr(cell, "root_container", None) is not None else []) + list(containers)
    root = tabs[0] if len(tabs) == 1 else rrb.Tabs(*tabs)
    return rrb.Blueprint(root, collapse_panels=False)


__all__ = ["DISPLAY_UNITS", "PARTS_ROOT", "Leaf", "PagePlan", "display_unit", "page_plan", "part_root", "parts_blueprint"]
