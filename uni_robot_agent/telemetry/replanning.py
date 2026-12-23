"""Read-only diagnostics for explicit replan reports in a saved trajectory."""
from __future__ import annotations

from collections import defaultdict
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
import sys
from typing import Any


@dataclass(frozen=True)
class ReplanSummary:
    """Job counts, except for unlinked_reports which counts individual reports."""

    ready: int
    unresolved: int
    operator_required: int
    unmatched_ready: int
    unlinked_reports: int

    @property
    def failures(self) -> int:
        return self.ready + self.unresolved + self.operator_required

    @property
    def ready_fraction(self) -> float | None:
        """Share of identified failures with explicit readiness, not task success."""
        return self.ready / self.failures if self.failures else None


@dataclass(frozen=True)
class ReplanCost:
    """Evidence for one failed job. None means the interval could not be measured."""

    session_id: str
    failed_job_id: str
    status: str
    time_to_ready_s: float | None
    native_step_delta: int | None
    observations: int
    refused_calls: int
    cancelled_jobs: int


@dataclass(frozen=True)
class _Point:
    seq: int | None
    time: float | None
    steps: int | None

    @classmethod
    def read(cls, event: Mapping[str, Any], output: dict[str, Any]) -> _Point:
        seq = event.get("event_seq")
        timestamp = event.get("timestamp")
        # Trajectories use Unix seconds. Ignore invalid clocks independently of steps.
        time = timestamp if type(timestamp) in (float, int) and 0 <= timestamp <= sys.float_info.max else None
        state = output.get("state")
        steps = state.get("native_steps") if isinstance(state, dict) else None
        return cls(
            seq if type(seq) is int and seq > 0 else None,
            time,
            steps if type(steps) is int and steps >= 0 else None,
        )

    def precedes(self, other: _Point | None) -> bool:
        """File order can differ from publication order across worker threads."""
        return other is None or (self.seq is not None and (other.seq is None or self.seq < other.seq))


@dataclass
class _Trace:
    failure: _Point | None = None
    ready: _Point | None = None
    blocked: bool = False
    observations: set[str] = field(default_factory=set)
    refusals: set[int] = field(default_factory=set)
    cancelled: set[str] = field(default_factory=set)

    def cost(self, session: str, job: str) -> ReplanCost:
        start, end = self.failure, self.ready
        status = "operator_required" if self.blocked else "ready" if end else "unresolved"
        elapsed: float | None = None
        steps: int | None = None
        if (not self.blocked and start and end and start.seq is not None
                and end.seq is not None and end.seq > start.seq):
            if start.time is not None and end.time is not None and end.time >= start.time:
                elapsed = float(end.time - start.time)
            if start.steps is not None and end.steps is not None and end.steps >= start.steps:
                steps = end.steps - start.steps
        return ReplanCost(
            session_id=session, failed_job_id=job, status=status,
            time_to_ready_s=elapsed, native_step_delta=steps, observations=len(self.observations),
            refused_calls=len(self.refusals), cancelled_jobs=len(self.cancelled),
        )


def _scan(events: Iterable[Mapping[str, Any]]) -> tuple[dict[tuple[str, str], _Trace], int]:
    """Keep only identities and counters, not image metadata or full tool outputs."""
    traces: dict[tuple[str, str], _Trace] = defaultdict(_Trace)
    unlinked = 0
    for event in events:
        if event.get("type") != "ToolResult":
            continue
        output = event.get("output")
        if not isinstance(output, dict):
            continue
        report = output.get("replan")
        if not isinstance(report, dict):
            continue
        job = report.get("failed_job_id")
        execution = event.get("execution_id")
        session = event.get("session_id", "")
        if not isinstance(session, str) or not isinstance(job, str) or not job:
            # Inline actions may not have a job ID. Never join them by proximity.
            unlinked += 1
            continue
        trace = traces[session, job]
        point = _Point.read(event, output)
        phase = report.get("phase")
        if phase == "ready_to_replan":
            snapshot = report.get("snapshot_id")
            if (event.get("success") is True and isinstance(snapshot, str) and snapshot
                    and output.get("snapshot_id", snapshot) == snapshot
                    and isinstance(execution, str) and execution and execution != job):
                trace.observations.add(execution)
                if point.precedes(trace.ready):
                    trace.ready = point
            else:
                unlinked += 1
        elif execution == job and phase in ("operator_required", "observation_required"):
            # Rejections and stale observations can repeat the original report.
            if point.precedes(trace.failure):
                trace.failure = point
            trace.blocked |= phase == "operator_required"
            cancelled = report.get("cancelled_jobs")
            if isinstance(cancelled, list):
                trace.cancelled.update(item["job_id"] for item in cancelled
                                       if isinstance(item, dict) and isinstance(item.get("job_id"), str)
                                       and item["job_id"])
        elif output.get("reason") == "replan_required" and output.get("no_execution") is True:
            if point.seq is not None:
                trace.refusals.add(point.seq)
        elif phase in ("observation_required", "result_unread", "operator_required"):
            snapshot = output.get("snapshot_id")
            if isinstance(execution, str) and execution and isinstance(snapshot, str) and snapshot:
                trace.observations.add(execution)
    return traces, unlinked


def replan_costs(events: Iterable[Mapping[str, Any]]) -> list[ReplanCost]:
    """Observed overhead per identified failure, not a counterfactual task cost."""
    traces, _ = _scan(events)
    return [trace.cost(*key) for key, trace in traces.items() if trace.failure is not None]


def summarize_replans(events: Iterable[Mapping[str, Any]]) -> ReplanSummary:
    """Correlate original action reports and fresh observations by job, not time."""
    traces, unlinked = _scan(events)
    failures = {key for key, trace in traces.items() if trace.failure}
    blocked = {key for key, trace in traces.items() if trace.blocked}
    observations = {key for key, trace in traces.items() if trace.ready}

    ready = (observations & failures) - blocked
    return ReplanSummary(
        ready=len(ready),
        unresolved=len(failures - ready - blocked),
        operator_required=len(blocked),
        unmatched_ready=len(observations - failures),
        unlinked_reports=unlinked,
    )
