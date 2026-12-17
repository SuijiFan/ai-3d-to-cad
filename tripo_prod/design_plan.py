"""Closed set of design operations. No arbitrary scripts or file names in a plan."""

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, PositiveFloat, model_validator

Name = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]{0,31}$")]
XY = Annotated[list[float], Field(min_length=2, max_length=2)]
XYZ = Annotated[list[float], Field(min_length=3, max_length=3)]


class Spec(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, strict=True, str_strip_whitespace=True)


class Box(Spec):
    min_mm: XYZ
    max_mm: XYZ

    @model_validator(mode="after")
    def ordered(self):
        if any(a >= b for a, b in zip(self.min_mm, self.max_mm)):
            raise ValueError("min_mm must be below max_mm on all axes")
        return self


class Keepout(Box):
    name: Name


class Protected(Keepout):
    owner: Name


class Pocket(Box):
    op: Literal["pocket"]
    part: Name
    radius_mm: float = Field(ge=0)
    min_skin_mm: PositiveFloat


class Extract(Box):
    op: Literal["extract"]
    part: Name
    name: Name
    radius_mm: float = Field(ge=0)
    gap_mm: float = Field(ge=0)
    rotate_z_deg: float = 0.


class Parting(Spec):
    op: Literal["parting"]
    part: Name
    positive: Name
    negative: Name
    z_mm: float


class Locators(Spec):
    op: Literal["locators"]
    base: Name
    mate: Name
    centers_mm: list[XY] = Field(min_length=1)
    z_mm: float
    radius_mm: PositiveFloat
    height_mm: PositiveFloat
    clearance_mm: PositiveFloat
    wall_mm: PositiveFloat
    chamfer_mm: float = Field(default=0, ge=0)


class Hollow(Spec):
    op: Literal["hollow"]
    part: Name
    wall_mm: PositiveFloat
    pitch_mm: PositiveFloat


class Button(Spec):
    op: Literal["button"]
    part: Name
    name: Name
    center_mm: XY
    radius_mm: PositiveFloat
    clearance_mm: PositiveFloat
    inner_z_mm: float
    lip_radius_mm: PositiveFloat
    lip_height_mm: PositiveFloat
    axial_gap_mm: PositiveFloat
    travel_mm: PositiveFloat


class Cylinder(Spec):
    kind: Literal["cylinder"]
    start_mm: XYZ
    end_mm: XYZ
    radius_mm: PositiveFloat


class Block(Box):
    kind: Literal["box"]
    rotate_z_deg: float = 0.


class Feature(Spec):
    """Local stock, removal tool or separate component in the inspection frame."""
    op: Literal["feature"]
    part: Name
    mode: Literal["add", "cut", "new"]
    geometry: Annotated[Cylinder | Block, Field(discriminator="kind")]


class Pivot(Spec):
    op: Literal["pivot"]
    base: Name
    mate: Name
    name: Name
    start_mm: XYZ
    end_mm: XYZ
    radius_mm: PositiveFloat
    clearance_mm: PositiveFloat
    head_radius_mm: PositiveFloat
    head_height_mm: PositiveFloat
    min_wall_mm: PositiveFloat
    min_bearing_mm: PositiveFloat
    lock_test_deg: float | None = Field(default=None, gt=0, lt=180)


class Joint(Spec):
    name: Name
    parent: Name
    child: Name
    kind: Literal["fixed", "revolute", "prismatic"]
    origin_mm: XYZ = [0., 0., 0.]
    axis: XYZ = [0., 0., 1.]
    limits: XY = [0., 0.]
    guide_play_mm: PositiveFloat | None = None


class Envelope(Cylinder):
    """Conservative cylindrical occupied volume, relative to the host's home pose."""
    name: Name
    parent: Name
    active: Literal["home", "path", "target"]


class PointMass(Spec):
    part: Name
    point_mm: XYZ
    mass_g: PositiveFloat


class SupportCase(Spec):
    """Level table, -Z gravity, rigid links held at the commanded target."""
    density_g_cm3: PositiveFloat
    masses: list[PointMass] = Field(default_factory=list)
    min_margin_mm: PositiveFloat


class LoadCase(Spec):
    density_g_cm3: PositiveFloat
    gravity: XYZ
    masses: list[PointMass]
    capacities: dict[Name, PositiveFloat]
    factor: float = Field(ge=1)


class Gauge(Spec):
    """Distance between witness points at the last commanded pose."""
    name: Name
    first: Name
    point_a_mm: XYZ
    second: Name
    point_b_mm: XYZ
    target_mm: float = Field(ge=0)
    tolerance_mm: PositiveFloat


class Mechanism(Spec):
    joints: list[Joint] = Field(min_length=1)
    waypoints: list[dict[Name, float]] = Field(min_length=1, max_length=128)
    clearance_mm: PositiveFloat
    envelopes: list[Envelope] = Field(default_factory=list)
    gauges: list[Gauge] = Field(default_factory=list)
    loads: LoadCase | None = None
    support: SupportCase | None = None
    workspace: Box | None = None
    target_box_mm: list[PositiveFloat] | None = Field(default=None, min_length=3, max_length=3)

    def validate_tree(self, names, boxes, operations):
        nodes = {j.child: j for j in self.joints}
        active = {j.name for j in self.joints if j.kind != "fixed"}
        if (not active or len(nodes) != len(self.joints)
                or len({j.name for j in self.joints}) != len(self.joints)
                or set(nodes) - names or len(names - set(nodes)) != 1):
            raise ValueError("Expected one rooted mechanism with unique links and joint names")
        for j in self.joints:
            if j.parent not in names or not any(j.axis):
                raise ValueError(f"{j.name}: invalid parent or axis")
            seen = set()
            node = j.child
            while node in nodes:
                if node in seen:
                    raise ValueError("Cyclic mechanism")
                seen.add(node)
                node = nodes[node].parent
            lo, hi = j.limits
            if not lo <= 0 <= hi or (lo == hi) != (j.kind == "fixed"):
                raise ValueError(f"{j.name}: joint limits must include home")
            if (j.kind == "prismatic") != (j.guide_play_mm is not None):
                raise ValueError("Prismatic joints require a transverse play test")
        if any(set(p) != active for p in self.waypoints):
            raise ValueError("Each waypoint must command every movable joint")
        for j in nodes.values():
            if j.kind == "fixed":
                continue
            values = [p[j.name] for p in self.waypoints]
            if not any(values) or min(values) < j.limits[0] or max(values) > j.limits[1]:
                raise ValueError(f"{j.name}: untested joint or limit exceeded")
        pivots = [op for op in operations if isinstance(op, Pivot)]
        rotating_pairs = [{j.parent, j.child} for j in self.joints if j.kind == "revolute"]
        if any({p.base, p.mate} not in rotating_pairs for p in pivots):
            raise ValueError("Pivot or lock is not on a revolute pair")
        for j in self.joints:
            if j.kind == "revolute":
                matches = [p for p in pivots if not p.lock_test_deg and {p.base, p.mate} == {j.parent, j.child}]
                if len(matches) != 1:
                    raise ValueError(f"{j.name}: bind this axis to one physical pivot")
                pin = nodes.get(matches[0].name)
                if not pin or pin.kind != "fixed" or pin.parent not in (j.parent, j.child):
                    raise ValueError(f"{j.name}: pin must travel with one of its bearing links")
        zones = {e.name for e in self.envelopes}
        if (len(zones) != len(self.envelopes) or zones & (names | boxes | {j.name for j in self.joints})
                or any(e.parent not in names for e in self.envelopes)):
            raise ValueError("Invalid occupied volume name or parent")
        if any({g.first, g.second} - names for g in self.gauges):
            raise ValueError("Gauge references an unknown part")
        if self.loads and (set(self.loads.capacities) != active or any(
                m.part not in names for m in self.loads.masses)):
            raise ValueError("Load cases require known links and one capacity per moving joint")
        if self.support and any(m.part not in names for m in self.support.masses):
            raise ValueError("Support payloads must belong to retained links")


class Removal(Spec):
    part: Name
    direction: XYZ
    distance_mm: PositiveFloat
    step_mm: float = Field(gt=0, le=1)


Operation = Annotated[Pocket | Extract | Parting | Locators | Hollow | Button | Feature | Pivot, Field(discriminator="op")]


class PrintSections(Spec):
    part: Name
    cuts_x_mm: list[float] = Field(min_length=1)


class DesignPlan(Spec):
    mesh_sha256: str = Field(pattern=r"^[0-9a-f]{64}$")
    title: str = Field(min_length=1, max_length=90)
    use_case: str = Field(min_length=1)
    process: Literal["display", "fdm", "injection_concept"]
    material: str = Field(min_length=1)
    printer: str | None = None
    min_draft_deg: float | None = Field(default=None, gt=0, lt=90)
    assumptions: list[str]
    protected: list[Protected] = Field(min_length=1)
    operations: list[Operation] = Field(min_length=1)
    keepouts: list[Keepout]
    removals: list[Removal] = Field(min_length=1)
    mechanism: Mechanism | None = None
    section_y_mm: float = 0
    print_sections: list[PrintSections] = Field(default_factory=list)

    @model_validator(mode="after")
    def consistent(self):
        if self.process == "injection_concept" and not any(
                isinstance(op, Parting) for op in self.operations):
            raise ValueError("Injection review needs an explicit parting plane")
        if (self.process == "fdm") != bool(self.printer):
            raise ValueError("Specify a printer for FDM only")
        if (self.process == "injection_concept") != (self.min_draft_deg is not None):
            raise ValueError("Specify min_draft_deg for injection concepts only")
        if len({p.name for p in self.protected}) != len(self.protected):
            raise ValueError("Duplicate protected region")
        names = {"body"}
        last_phase = 0
        for op in self.operations:
            phase = 2 if isinstance(op, (Button, Pivot)) else 1 if isinstance(op, Locators) else 0
            if phase < last_phase:
                raise ValueError("Complete shell operations before locators and add buttons last")
            last_phase = phase
            if isinstance(op, Locators):
                if {op.base, op.mate} - names:
                    raise ValueError("Unknown shell for locators")
                continue
            if isinstance(op, Pivot):
                if {op.base, op.mate} - names or op.base == op.mate:
                    raise ValueError("A pivot needs two existing bearing parts")
                add = [op.name]
            elif isinstance(op, Feature) and op.mode == "new":
                add = [op.part]
            elif op.part not in names:
                raise ValueError(f"Unknown input part: {op.part}")
            elif isinstance(op, Parting):
                add = [op.positive, op.negative]
                names.remove(op.part)
            elif isinstance(op, (Extract, Button)):
                add = [op.name]
            else:
                continue
            for name in add:
                if name in names or name in {"con", "nul", "prn", "aux"} or (
                        name[:3] in {"com", "lpt"} and name[3:].isdigit()):
                    raise ValueError(f"Duplicate or reserved output part: {name}")
                names.add(name)
        sectioned = {s.part for s in self.print_sections}
        if sectioned and (self.process != "fdm" or sectioned - names or len(sectioned) != len(self.print_sections)):
            raise ValueError("Specify print sections only once per final FDM part")
        if {p.owner for p in self.protected} - names:
            raise ValueError("Protected regions need named final owners")
        removed = {r.part for r in self.removals}
        boxes = {k.name for k in self.keepouts}
        if len(boxes) != len(self.keepouts) or boxes & names:
            raise ValueError("Keepouts need unique names distinct from parts")
        if self.mechanism is not None:
            locks = {p.name for p in self.operations if isinstance(p, Pivot) and p.lock_test_deg}
            if {m.part for m in self.removals[:len(locks)]} != locks:
                raise ValueError("Withdraw locks before articulating or disassembling the mechanism")
            self.mechanism.validate_tree(names - locks, boxes, self.operations)
        elif any(isinstance(op, Pivot) for op in self.operations):
            raise ValueError("A pivot requires a mechanism and a tested path")
        if removed - names - boxes or len(removed) != len(self.removals) or len(names - removed) != 1:
            raise ValueError("Remove each final part once, leaving exactly one fixed part")
        return self
