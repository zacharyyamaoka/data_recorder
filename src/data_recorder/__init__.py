"""data_recorder: a drop-in flight recorder for robot streams, logged into Rerun (docs/CONTRACT.md)."""

from __future__ import annotations

from typing import Any

__all__ = ["Recorder"]


# WHY lazy: `data_recorder.tap.Publisher` is what a producer imports. It is stdlib only, and importing it must never
# pull in rerun (a producer on a real-time loop should not pay for a viewer SDK it never uses).
def __getattr__(name: str) -> Any:
    if name == "Recorder":
        from data_recorder.recorder import Recorder

        return Recorder
    raise AttributeError(f"module 'data_recorder' has no attribute {name!r}")
