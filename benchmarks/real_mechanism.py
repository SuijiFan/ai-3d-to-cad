"""Flip-up dial shield for the inspected Tripo desktop DAC, in its inspection frame."""


def real_plan(sha: str) -> dict:
    # At z=40 the dial covers x=9.47..60.27 and y=-24.65..26.10.
    # The rear mounting sites at (18,38) and (52,38) are near z=26.2.
    ops = []

    def stock(part, geometry, mode="add"):
        ops.append(dict(op="feature", part=part, mode=mode, geometry=geometry))

    def cylinder(start, end, radius):
        return dict(kind="cylinder", start_mm=start, end_mm=end, radius_mm=radius)

    for x in (14, 48):
        stock("body", dict(kind="box", min_mm=[x, 32, 24], max_mm=[x + 8, 44, 46]))
        stock("body", cylinder([x, 38, 46], [x + 8, 38, 46], 6))
    stock("guard", cylinder([35, 0, 45.5], [35, 0, 49.5], 28.5), "new")
    stock("guard", dict(kind="box", min_mm=[26, 20, 45.5], max_mm=[44, 38, 49.5]))
    stock("guard", cylinder([24, 38, 46], [46, 38, 46], 5.5))
    for y in (-23, -20, -17):
        stock("guard", cylinder([27, y, 49.5], [43, y, 49.5], 0.8))
    ops.append(dict(op="pivot", base="body", mate="guard", name="pin",
                    start_mm=[57, 38, 46], end_mm=[13, 38, 46], radius_mm=2.2,
                    clearance_mm=0.55, head_radius_mm=4.5, head_height_mm=2.5,
                    min_wall_mm=1.6, min_bearing_mm=5))
    return dict(
        mesh_sha256=sha, title="Desktop DAC / flip-up volume guard",
        use_case="Shield the original volume dial from accidental top contact and lift clear for access.",
        process="display", material="Concept polymer", section_y_mm=0,
        assumptions=[
            "Knobs and housing retain the scanned geometry. Only the bearing supports are added.",
            "A user holds the cover open. No spring, latch or axial pin lock is modeled.",
            "Uniform density and holding torque are assumed for the gravity check only.",
        ],
        protected=[
            dict(owner="body", name="volume", min_mm=[8, -27, 27], max_mm=[62, 27, 44]),
            dict(owner="body", name="trim_controls", min_mm=[-62, -15, 27], max_mm=[-8, 7, 39]),
            dict(owner="body", name="chassis", min_mm=[-83, -64, -44], max_mm=[83, 64, 23]),
        ],
        operations=ops, keepouts=[],
        removals=[dict(part="pin", direction=[1, 0, 0], distance_mm=120, step_mm=1),
                  dict(part="guard", direction=[0, 0, 1], distance_mm=120, step_mm=1)],
        mechanism=dict(
            joints=[dict(name="lift", parent="body", child="guard", kind="revolute",
                         axis=[-1, 0, 0], origin_mm=[35, 38, 46], limits=[0, 90]),
                    dict(name="mount", parent="body", child="pin", kind="fixed")],
            waypoints=[{"lift": 90}], clearance_mm=0.2,
            envelopes=[dict(kind="cylinder", name="hand_access", parent="body", active="target",
                            start_mm=[35, 0, 44], end_mm=[35, 0, 104], radius_mm=27)],
            gauges=[dict(name="open_dial_access", first="body", second="guard",
                         point_a_mm=[35, 0, 42.37], point_b_mm=[35, 0, 45.5],
                         target_mm=56.03, tolerance_mm=0.1)],
            loads=dict(density_g_cm3=1.2, gravity=[0, 0, -9.81], masses=[],
                       capacities={"lift": 0.025}, factor=1.5),
        ),
    )
