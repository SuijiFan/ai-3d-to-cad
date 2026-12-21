# From a mesh to a supplier review

[中文](FACTORY_REVIEW.md) · [Overview](../README.md) · [Quickstart](QUICKSTART.md)

Run these commands with AI-3D-to-CAD v1.4.0. Check the blank at ejection, the intermediate stock at each machining operation and the finished parts in assembly. Record the intended service procedure, batch size, resin or metal grade, surface finish and mating components with the design. Unconfirmed inputs remain open for review.

## Review a STEP solid

Use a single positive, valid solid and give coordinates in its global frame in millimetres. Split an assembly into parts before running the check. Use a new output file each time.

```sh
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
```

The [quickstart](QUICKSTART.md) includes generated inputs. A successful exit means that the computation ran. Read `result`, the input hash and the chosen axis before deciding what to change.

- **Straight pull.** For each face, up to 64 candidate lines test for multiple material intervals. The checker validates crossings and intermediate solid and void classifications. Reconstruct each example at `origin_mm + t * axis`, with `t` taken from the interval endpoints. Inspect skipped lines separately. A low count can miss local obstructions. Line counts depend on sampling and cannot measure defect area. The low-draft area estimate uses area weights with up to 512 normal probes on large curved faces.
- **Planar coverage.** For a solid bounded by planes and straight edges, the checker also projects the triangulated boundary onto a plane normal to the pull axis. Half the sum of projected triangle areas minus the projected union gives the extra coverage. A third material interval adds another layer of area. Review shutoffs, ejection, parting, shrinkage and warpage separately.
- **Concentric turning.** Specify a point on the spindle and its direction. The program compares the part with copies rotated by 90° and 37°. A two-way difference above 0.00001 mm³ at either angle indicates a feature that breaks rotational symmetry. Agreement at these two angles leaves tool reach, holding, cutting sequence and machine capability open.

For preliminary mesh analysis, `factory-dfm` distinguishes geometry checks, assumed injection scenarios and estimates with a matching resin. Inspect `analysis_scope`, `step_representation` and `step_volume_comparison`. An exported STEP can be valid and still differ from the design, especially when it approximates a mesh with planar facets. Check the features and critical dimensions against the source.

## Compare controller designs

Supply a closed Y-up GLB of a two-plane desktop controller with three raised round controls. Set the calibrated width in millimetres. The following example uses 165 mm. Each output directory must be new. The GLB and manufacturing files from local evaluations are excluded from the software distribution.

```sh
python -m benchmarks.shop_panel controller.glb out/compare --width 165
python -m benchmarks.service_panel controller.glb out/service_c --width 165
python -m benchmarks.check_joint out/service_c
```

| Variant | Geometry | Review question |
| --- | --- | --- |
| A | Four integral screw bosses and a removable base | Do the backs of the bosses or the lip trap the core? |
| B | A continuous lap, reversed inner taper and a proposed bonded closure | Can the joint meet service, adhesive and aging requirements? |
| C | The drafted lap with four separate machined lugs and eight side and bottom screws | Can the cover come off while the side fasteners and lugs stay in place? |

The example uses a 1° screening angle. B and C impose a 1.1° minimum taper on three groups of outer walls. Confirm both assumptions with the toolmaker. This reconstruction is specific to the illustrated form, symmetric side drafts and supported drawing sizes. Use individual STEP checks on other part families.

### Read the output

- `assembly.step` and `finished/` hold the assembly and its individual parts. A and B each include five parts. C includes 17. Its `validation/` directory contains intermediate five-part checks only.
- `stock/` and `removal/` describe intermediate shapes and ideal volumes to subtract. Keep these out of the purchase list. They do not define CAM paths. The program reads the STEP files back, applies the operations in `replay.order` and compares missing and excess material against the target.
- In C, the four identical lugs use the same drawing. Rotate by 180° about Z for the opposite wall. The two tapped axes are offset by 6 mm along Y. The [candidate screw](https://www.nbk1560.com/en/products/specialscrew/nedzicom/miniaturescrew/SSH/SSH-M3/SSH-M3-8/) uses a simplified head and a major-diameter envelope. Never infer the tap drill size from that envelope.
- `dials.dxf` covers the knobs. For C, use `lug.dxf`, `mounts.dxf` and `axes.csv` to review the tapped features and locate the eight stepped holes. Side holes follow the wall normals. The BOM and first-article sheet contain review proposals with unsigned tolerances.
- `checks.json` records the independent comparison against each finished STEP, all 136 part pairs, the 25 intended contacts and lug interchangeability. Rerunning `check_joint` verifies an existing report. Consult `audit.json` for process checks, fit scenarios and service access. `exterior.json` checks sampled views against the source. Shape deviation budgets are separate from shop tolerances.

### Check service access

Remove the four bottom screws and lower the cover. For a lug, support it, remove its side screw, move the lug inward by 1 mm and lower it 25 mm. During assembly, fixture all four lower faces to the seam plane. The motion check sweeps leading faces of enclosing planar blanks over each straight stroke and checks cylindrical tool and screw envelopes. Boundary contact is allowed. Positive material overlap blocks the move.

Physical thread engagement, tightening torque, clamping pressure, creep, wiring, hand clearance, assembly trials and cycle life still need verification. These reports keep `ready_for_tooling` and `ready_for_production` false. Obtain supplier review and first-article measurements before release.

## Corner trial and simultaneous hole fit

Use a fresh `service_panel` run for the next two commands. For an example that generates all its own geometry, start with the [cover demo](QUICKSTART.md#reproduce-the-cover-fit).

```sh
python -m benchmarks.joint_coupon out/service_c out/corner
python -m tripo_prod.pattern_fit out/service_c/bottom_nominal.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0 -o out/nominal.json
```

The coupon clips only the two housing parts. It retains the original lug, both screws and their assembled coordinates. Check source hashes, cut limits, comparison against the reimported STEP solids and all ten part pairs, including seven expected contacts in `out/corner/checks.json`. Cut edges change stiffness. Test housing warpage and repeated fastening on full parts.

Keep the nominal CSV for reference. Copy the blank `bottom_inspection.csv` per specimen, fill in measured values and rerun the second command with that file and a fresh output path. Other rigid plates with parallel counterbored holes can use the same UTF-8 header. List every required site exactly once. Measure in mm in a single registered fixture frame.

- Record the screw axis on the fixed part and the through bore and counterbore axes separately on the movable plate. Use finished bore, counterbore, shank and head diameters.
- For `gap_mm`, subtract the seated plate support Z from lug underside Z at that site. Negative means interference. A uniform positive offset can leave all four lugs unsupported despite zero height spread.
- Supply a verified circular XY travel radius in `--travel-mm`. Use zero if uncertain. Optional `--reserve-mm` sets extra radial margin and `--max-gap-mm` permits positive gaps only. Both default to zero. Account for measurement uncertainty separately.

With rotation fixed, the solver intersects allowable translation disks and bisects the minimum margin across shank clearance, head clearance and bearing width. `fit_at_datum` checks zero shift. `fit_with_translation` checks the best shared shift and all signed gaps. Per-site results refer to that shift. The net radial margin must exceed a numerical threshold of 1e-8 mm. Exit codes are 0 for fit, 1 for a failed fit with a diagnostic report, and 2 for input or file errors. A failed result offers no usable shift.

The model assumes separate non-overlapping counterbores, coaxial screw heads and shanks, axes parallel to Z and unchanged seat heights over travel. Recheck the locating lip, housing, removal path and seating after moving. The check excludes tilt, preload, threads, deformation and endurance.

### Register against the housing and lugs

Add `--stops stops.csv` to `pattern_fit` for directional limits. The header is `name,nx,ny,clearance_mm`. Give each row a unique name and a nonzero XY vector pointing toward decreasing clearance. The solver normalizes this vector. Measure clearance at the datum along the XY direction. Include all applicable stops. For example, `corner,1,1,0.4` limits travel along the diagonal to 0.4 mm.

The solver clips translation disks against half-planes while maximizing the minimum margin. The fixture radius remains a hard bound. `--reserve-mm` affects only the screw pattern. Review the net hole margin in `min_margin_mm`, directional margins in `stop_slack_mm` and the minimum across both in `joint_margin_mm`. Seating must also pass.

For the C controller, copy `bottom_nominal.csv` to `out/trial.csv` and subtract 0.34 from X and Y of each bore and counterbore to simulate an offset drilling setup. Use the complete `service_panel` output. This diagonal trial differs from the +0.50 mm X offset in the generated demo.

```sh
python -m benchmarks.register_cover out/service_c out/trial.csv out/registered --travel-mm 0.5
python -m tripo_prod.pattern_fit out/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.5 --stops out/registered/stops.csv -o out/replay.json
```

The replay changes only plate hole centers and diameters. It retains nominal counterbore depth, screw axes, hardware and seat heights. If these change, use the measured CSV with `pattern_fit` and update the CAD independently.

`tripo_prod.lip_stops.lip_stops(upper, base, lugs)` supports a horizontal rim, one convex polygonal opening and a polygonal lip with planar walls and straight edges. It clips geometry to the lip height band and projects plane normals onto XY. The fixed lugs constrain motion in the opposite direction to the moving inner wall. Each `lug_N` is a direction with the tightest clearance across lugs. Curves, ribs and multiple openings require separate modeling.

Compare both poses in `registration.json`. The joint margin must exceed the profile extraction threshold of 1e-6 mm. The program checks the drilled cover against the other 16 parts and sweeps the undrilled blank down 25 mm with bottom screws removed. Check `assembly_verified` and `checks.json` for the reimported 17 solids and 136 pairs. Trial assemblies still require seam, finish, fixture and physical fit checks.
