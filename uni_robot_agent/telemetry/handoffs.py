"""Offline actor-to-Direct transitions from gripper tool receipts."""
from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from itertools import groupby
import math
from typing import Any


@dataclass(frozen=True)
class ActorHandoff:
    """One actor streak followed by a nonempty streak of Direct commands."""

    session_id: str
    actor_ids: tuple[str, ...]
    last_assessment: str | None
    direct_ids: tuple[str, ...]
    direct_tools: tuple[str, ...]
    native_steps: int | None
    elapsed_s: float | None


@dataclass(frozen=True)
class _Receipt:
    execution_id: str
    tool: str
    timestamp: float | None
    steps: int | None
    assessment: str | None


def _object(value: Any) -> dict:
    return value if isinstance(value, dict) else {}


def _receipt(event: Mapping[str, Any], output: dict, facts: dict) -> _Receipt | None:
    """Require positive execution evidence. Unresolved work breaks a streak."""
    actor = event["tool_name"] == "actor_act"
    count = facts.get("executed_actions" if actor else "steps_executed")
    if (type(count) is not int or count <= 0 or facts.get("execution_started") is False
            or facts.get("execution_uncertain") or output.get("execution_uncertain")):
        return None
    steps = facts.get("executed_native_steps")
    status = _object(output.get("assessment")).get("execution_status")
    timestamp = event.get("timestamp")
    return _Receipt(
        event["execution_id"], event["tool_name"],
        timestamp if type(timestamp) in (int, float) and math.isfinite(timestamp) else None,
        steps if type(steps) is int and steps >= 0 else None,
        status if isinstance(status, str) else None,
    )


def actor_handoffs(events: Iterable[Mapping[str, Any]]) -> list[ActorHandoff]:
    """Read only gripper action results, in event order rather than file or clock order."""
    sessions: dict[str, dict[int, _Receipt | None]] = {}
    for event in events:
        name = event.get("tool_name")
        if event.get("type") != "ToolResult" or name not in ("actor_act", "move", "grasp", "release", "hold"):
            continue
        output = _object(event.get("output"))
        facts = _object(output.get("execution" if name == "actor_act" else "feedback"))
        if output.get("no_execution") is True or facts.get("no_execution") is True:
            continue
        session = event.get("session_id", "")
        seq, execution = event.get("event_seq"), event.get("execution_id")
        if not isinstance(session, str) or type(seq) is not int or seq <= 0:
            continue
        rows = sessions.setdefault(session, {})
        if not isinstance(execution, str) or not execution:
            rows[seq] = None
            continue
        receipt = _receipt(event, output, facts)
        rows[seq] = receipt if rows.get(seq, receipt) == receipt else None

    result: list[ActorHandoff] = []
    for session, rows in sessions.items():
        actors: list[_Receipt] = []
        ordered: list[_Receipt | None] = []
        seen: set[str] = set()
        for seq in sorted(rows):
            row = rows[seq]
            if row is not None:
                if row.execution_id in seen:
                    continue
                seen.add(row.execution_id)
            ordered.append(row)
        for kind, group in groupby(ordered, lambda r: None if r is None else r.tool == "actor_act"):
            if kind is None:
                actors = []
            elif kind:
                actors = [r for r in group if r is not None]
            elif actors:
                direct = [r for r in group if r is not None]
                start, end = actors[-1].timestamp, direct[-1].timestamp
                steps = [r.steps for r in direct if r.steps is not None]
                result.append(ActorHandoff(
                    session_id=session,
                    actor_ids=tuple(r.execution_id for r in actors),
                    last_assessment=actors[-1].assessment,
                    direct_ids=tuple(r.execution_id for r in direct),
                    direct_tools=tuple(r.tool for r in direct),
                    native_steps=sum(steps) if len(steps) == len(direct) else None,
                    elapsed_s=end - start if start is not None and end is not None and end >= start else None,
                ))
    return result
