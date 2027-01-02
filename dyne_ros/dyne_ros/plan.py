"""A split plan made by dyne, read without ROS 2.

Reads ``plan.json`` from the output folder of ``dyne partition``, as written at dyne ``bd61ae5`` (format
``version`` 1; defined by ``crates/dyne-split/src/plan.rs``, ``PLAN_VERSION``). Only what the plan monitor shows is
read; every other field is left alone, so a plan with more fields still loads. Design: issue #34.
"""

from __future__ import annotations

import json
import pathlib
from dataclasses import dataclass, field

from . import status as st

PLAN_VERSION = 1


class PlanError(ValueError):
    """A plan the monitor cannot read."""


@dataclass(frozen=True)
class Part:
    id: int
    device: str
    units: int  # number of units (grid points, model pieces) the part computes
    memory_bytes: int | None
    solver: str
    target_class: str
    numeric: str
    artifact: str


@dataclass(frozen=True)
class Interface:
    id: int
    a: int
    b: int
    bytes: int | None
    rate_hz: str
    link: tuple[str, ...]


@dataclass
class Plan:
    version: int
    kind: str
    mode: str
    task: str
    parts: list[Part]
    interfaces: list[Interface]
    equivalence: str
    stability: str
    fallbacks: list[str] = field(default_factory=list)  # devices whose loss has a fallback plan


def count_units(ranges) -> int:
    """Units are given as inclusive ranges [[first, last], ...]."""
    n = 0
    for r in ranges:
        if not (isinstance(r, list) and len(r) == 2 and all(isinstance(x, int) for x in r) and r[1] >= r[0]):
            raise PlanError(f"a unit range is not [first, last]: {r!r}")
        n += r[1] - r[0] + 1
    return n


def _get(obj: dict, key: str, kind, where: str):
    v = obj.get(key)
    if not isinstance(v, kind):
        raise PlanError(f"{where}: '{key}' is missing or not {getattr(kind, '__name__', kind)}")
    return v


def parse_plan(text: str) -> Plan:
    try:
        obj = json.loads(text)
    except json.JSONDecodeError as e:
        raise PlanError(f"plan.json is not JSON: {e}") from e
    if not isinstance(obj, dict):
        raise PlanError("plan.json is not a JSON object")
    version = obj.get("version")
    if version != PLAN_VERSION:
        raise PlanError(f"plan format version {version!r} is not supported (this monitor reads version {PLAN_VERSION})")
    parts = []
    for p in _get(obj, "parts", list, "plan"):
        where = f"part {p.get('id') if isinstance(p, dict) else '?'}"
        if not isinstance(p, dict):
            raise PlanError("a part is not an object")
        target = p.get("target") if isinstance(p.get("target"), dict) else {}
        mem = p.get("memory_bytes")
        parts.append(Part(
            id=_get(p, "id", int, where),
            device=_get(p, "device", str, where),
            units=count_units(_get(p, "units", list, where)),
            memory_bytes=mem if isinstance(mem, int) else None,
            solver=str(p.get("solver", "")),
            target_class=str(target.get("class", "")),
            numeric=str(target.get("numeric", "")),
            artifact=str(p.get("artifact", "")),
        ))
    interfaces = []
    for i in obj.get("interfaces") or []:
        if not isinstance(i, dict):
            raise PlanError("an interface is not an object")
        where = f"interface {i.get('id')}"
        b = i.get("bytes")
        interfaces.append(Interface(
            id=_get(i, "id", int, where), a=_get(i, "a", int, where), b=_get(i, "b", int, where),
            bytes=b if isinstance(b, int) else None, rate_hz=str(i.get("rate_hz", "")),
            link=tuple(str(x) for x in i.get("link") or []),
        ))
    guarantees = obj.get("guarantees") if isinstance(obj.get("guarantees"), dict) else {}
    equivalence = guarantees.get("equivalence") if isinstance(guarantees.get("equivalence"), dict) else {}
    stability = guarantees.get("stability") if isinstance(guarantees.get("stability"), dict) else {}
    fallbacks = [str(f.get("failed_device")) for f in obj.get("fallbacks") or [] if isinstance(f, dict)]
    return Plan(version, str(obj.get("kind", "")), str(obj.get("mode", "")), str(obj.get("task", "")), parts,
                interfaces, str(equivalence.get("kind", "")), str(stability.get("status", "")), fallbacks)


def load_plan(plan_dir: str | pathlib.Path) -> Plan:
    path = pathlib.Path(plan_dir) / "plan.json"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        raise PlanError(f"cannot read {path}: {e.strerror or e}") from e
    return parse_plan(text)


def plan_statuses(plan: Plan) -> list[st.DeviceStatus]:
    """The /diagnostics entries for a plan: one for the plan, one per part."""
    summary = [
        ("version", str(plan.version)), ("kind", plan.kind), ("mode", plan.mode), ("task", plan.task),
        ("parts", str(len(plan.parts))), ("interfaces", str(len(plan.interfaces))),
        ("equivalence", plan.equivalence), ("stability", plan.stability),
        ("fallbacks", ",".join(plan.fallbacks)),
    ]
    summary += [(f"interface_{i.id}", f"part {i.a} - part {i.b}, {i.bytes} bytes at {i.rate_hz} Hz")
                for i in plan.interfaces]
    message = f"{len(plan.parts)} parts on {len({p.device for p in plan.parts})} devices, {plan.equivalence or 'no guarantee stated'}"
    out = [st.DeviceStatus(-1, "plan", st.OK, message, summary)]
    for p in plan.parts:
        values = [("device", p.device), ("units", str(p.units)), ("solver", p.solver), ("class", p.target_class),
                  ("numeric", p.numeric), ("memory_bytes", "" if p.memory_bytes is None else str(p.memory_bytes)),
                  ("artifact", p.artifact)]
        out.append(st.DeviceStatus(p.id, "plan_part", st.OK, f"on {p.device}: {p.units} units", values))
    return out


def error_status(message: str) -> st.DeviceStatus:
    return st.DeviceStatus(-1, "plan", st.ERROR, message, [])
