"""Bounded, failure-directed revision of an AI-authored plan. No executable patches."""
from collections import deque
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import Field, model_validator

from .design_plan import DesignPlan, Feature, Name, Spec
from .design_studio import _fresh, _write, execute_plan
from .print_sections import _guard


class Revision(Spec):
    """One atomic group of material changes, before any fittings or drilling."""
    name: Name
    when: Literal["assembly", "removal", "protected", "pivot", "motion", "support", "packing", "loads", "gauge"]
    reason: str = Field(min_length=1, max_length=280)
    features: list[Feature] = Field(min_length=1, max_length=32)

    @model_validator(mode="after")
    def existing_part(self):
        if any(f.mode == "new" for f in self.features):
            raise ValueError("Only add or cut material on an existing part")
        return self


class RepairPolicy(Spec):
    attempts: int = Field(default=6, ge=1, le=16)
    proposals: list[Revision] = Field(default_factory=list, max_length=12)
    allow_bonding: list[Name] = Field(default_factory=list, max_length=24)

    @model_validator(mode="after")
    def unique(self):
        if len({r.name for r in self.proposals}) != len(self.proposals):
            raise ValueError("Duplicate revision name")
        return self


def _diagnose(audit):
    if audit["passed"]:
        return "accepted"
    if "bed_failure" in audit:
        return "bed"
    for name in ("loads", "support", "packing", "motion", "stl_readback", "solids"):
        if audit.get(name, {}).get("passed") is False:
            return {"stl_readback":"removal", "solids":"assembly"}.get(name, name)
    if any(not row["passed"] for row in audit.get("protected", [])):
        return "protected"
    if audit["stage"].endswith(".pivot"):
        return "pivot"
    if any(not row["passed"] for row in audit.get("gauges", [])):
        return "gauge"
    return "unresolved"


def _cuts(plan, failure):
    """Search one then two X seams, balancing segment spans on a bounded grid."""
    name = failure["part"]
    bounds = np.array(failure["bounds_mm"])
    left, right = bounds[:, 0]
    # Reserve 4 mm on each bed edge. The actual orientation is tested again on every segment.
    limit = min(failure["bed_mm"][:2]) - 8.
    if right-left <= limit or right-left > 3*limit:
        return
    step = max(1., float(np.ceil((right-left)/300)))
    sites = []
    for x in np.arange(np.ceil(left+step), right-step, step):
        try:
            for dx in (-1., 0., 1.):
                _guard(name, x+dx, bounds, plan)
        except ValueError:
            continue
        sites.append(float(x))
    for n in (1, 2):
        options = []
        for cuts in combinations(sites, n):
            edges = (left, *cuts, right)
            spans = [b-a for a,b in zip(edges, edges[1:])]
            if max(spans) <= limit:
                options.append((max(spans), -min(spans), cuts))
        if options:
            yield list(min(options)[-1])


def _children(plan, audit, policy, used):
    failure = _diagnose(audit)
    base = plan.model_dump()
    if failure == "bed":
        bed = audit["bed_failure"]
        name = bed["part"]
        if name not in policy.allow_bonding or name in {s.part for s in plan.print_sections}:
            return
        for cuts in _cuts(plan, bed):
            section = dict(part=name, cuts_x_mm=cuts)
            updated = dict(base, print_sections=[*base["print_sections"], section])
            yield updated, dict(action="bond", **section), used
    for rule in policy.proposals:
        if rule.when != failure or rule.name in used:
            continue
        ops = base["operations"]
        slot = next((i for i, op in enumerate(ops) if op["op"] in ("pivot", "button", "locators")), len(ops))
        updated = dict(base, operations=ops[:slot]+[f.model_dump() for f in rule.features]+ops[slot:])
        yield updated, dict(action="edit", name=rule.name, reason=rule.reason), used | {rule.name}


def repair_plan(folder: Path, seed: dict, policy: RepairPolicy, out: Path):
    """Visit alternatives breadth-first. Rebuild every trial from the immutable source inspection."""
    plan = DesignPlan.model_validate(seed)
    _fresh(out)
    _write(out/"policy.json", policy.model_dump())
    queue = deque([(plan.model_dump(), None, dict(action="baseline"), frozenset())])
    seen = set()
    rows = []
    result = dict(status="searching", accepted=None, ready_for_production=False, trials=rows,
                  policy_sha256=sha256((out/"policy.json").read_bytes()).hexdigest())
    while queue and len(rows) < policy.attempts:
        candidate, parent, change, used = queue.popleft()
        key = sha256(json.dumps(candidate, sort_keys=True, allow_nan=False).encode()).hexdigest()
        if key in seen:
            continue
        seen.add(key)
        label = f"trial_{len(rows):02d}"
        path = out/label
        audit = execute_plan(folder, candidate, path)
        row = dict(id=label, parent=parent, change=change, outcome=_diagnose(audit),
                   error=audit.get("error"), plan_sha256=audit.get("plan_sha256"),
                   audit_sha256=sha256((path/"audit.json").read_bytes()).hexdigest())
        rows.append(row)
        if audit["passed"]:
            result.update(status="digital_review", accepted=label)
            break
        if row["outcome"] != "unresolved":
            validated = DesignPlan.model_validate(candidate)
            for updated, action, next_used in _children(validated, audit, policy, used):
                queue.append((updated, label, action, next_used))
        _write(out/"history.json", result)
    if result["accepted"] is None:
        result["status"] = "attempt_limit" if queue else "no_accepted_revision"
    _write(out/"history.json", result)
    return result
