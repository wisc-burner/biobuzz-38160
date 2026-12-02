# Clash report: "Concept v1 (Claude)" assembly

Date: 2026-12-01. Units are inches. Front (intake) is -Y, Z = 0 is the floor, X is left/right.

## Method

- Exported the concept assembly to Parasolid with the assembly flattened and stored it in the document. Imported it into a scratch Part Studio with the standard `importForeign` feature; this gave 1,420 bodies at their assembly positions.
- Ran FeatureScript `evCollision` through hedless `eval_featurescript`.
  - Fasteners (M3 screws and nuts) were excluded.
  - The tools were every concept part plus every COTS instance. Targets were pre-filtered by bounding box.
- Overlap volumes come from copy-and-intersect booleans where they were measured. Locations below are the overlap bounding box, (x, y, z) min to max.
- Results with only face contact or abutting (ABUT_*) were ignored.
- Pairs counted as expected fits:
  - shafts in bearings, hubs or bores
  - bearings in printed pockets
  - belts on pulleys
  - motors seated in their 90° gearboxes
  - gear meshes (30T/60T overlap 0.0018 in³; rack/pinion 0.0016 in³; tooth phase only)
  - balls compressed by wheels, belts or the flywheel
  - printed tabs that are printed integral with the part they mount to
- Re-checked after the fixes with a fresh export (exports 2 and 3).

## First pass (before fixes)

| Category | Real clashes | Expected fits ignored |
|---|---|---|
| printed vs printed | 8 | 10 |
| printed vs COTS | 13 | ~90 (shafts, bearings, belts on pulleys) |
| COTS vs COTS | 10 | gearbox internals, gear meshes |
| COTS vs frame | 14 | — |
| printed vs frame | 54 | — |
| ball path (phantom Pollen) vs frame | 7 | ball vs wheels/belts/hood |

## Fixed (concept FeatureScript v6 and COTS instances)

| # | Parts | Where (overlap box) | Fix |
|---|---|---|---|
| 1-6 | V-intake wheels on adjacent axles (2.1 in apart, 2.5 in wheels), 6 pairs per side | e.g. (-4.72,-7.06,0.6)-(-3.33,-6.39,1.1) | Wheels interleaved: the throat axle carries 1 wheel at z 1.45; the outer axle carries 2 wheels at z 0.85 and 2.05. |
| 7 | Lift roller 1 vs lift roller 2 (axles 1.4 in apart) | (0.15,-5.57,3.34)-(0.65,-4.33,5.13) | Interleaved across X: lift axle 1 has rollers at x ±0.6, lift axle 2 has one at x 0. This also clears the indexer belts (\|x\| ≥ 0.75). |
| 8-9 | Lift link belt and idler vs left V-drive REV 90° gearbox | (-2.95,-6.0,4.1)-(-2.7,-5.16,5.2) | Link belt moved inboard of the left lift plate (x -2.06..-1.71). The two 24T pulleys moved +0.85 in X. |
| 10-12 | Lift-axle-1 24T pulley vs left V gearbox | (-3.14,-6.08,4.11)-(-2.75,-5.16,4.42) | Same move as 8-9. |
| 13-14 | Hood rack vs hood entry and exit tubes (0.02 in) | (1.72,4.3,7.6)-(1.74,6.2,9.4) | Rack moved to x 1.76..2.20, outboard of the tube walls. |
| 15-18 | REV 30T pinion and servo shaft adapter vs hood entry tube and right shooter plate (the known 0.04 in issue); servo vs plate | (1.55,5.8,7.7)-(2.29,6.7,8.6) | Servo, adapter and 30T moved +0.2 in X. Pinion now runs in a 1.12 in hole through the right shooter plate. Servo sits 0.2 in off the plate (spacers). |
| 19-22 | Shooter cross-brace standoffs through both shooter plates | (±2.25..±2.5, 1.15-2.18, 9.4-11.3) | Standoffs end at the plate inner faces (x ±2.25). |
| 23-24 | Lift plate mount tabs inside the lift side plates | (±2.3..±2.55, -5.2..-4.4, 5.91-6.16) | Tabs start at the plate outer face (x ±2.55). |
| 25-28 | HD Hex flywheel motor pilot vs solid flywheel bearing boss (0.027 in³ each side) | (±2.5..±2.7, 3.24-3.76, 9.34-9.86) | Bosses bored to 0.53 in for the motor pilot; the 5 mm shaft then passes through the bearing. |
| 29 | Rear indexer pulley placeholders vs belts | (±0.75..±1.25, 3.13-3.73, 7.42-8.02) | Replaced by REV-41-1668 12T pulleys (r1 0.30 → 0.21, belt re-wrapped). Placeholders suppressed. |
| — | Lift ramp lip sat 0.10 in off the tiles | (-1.1..1.1, -4.23, 0.10) | Ramp underside made a wedge, so the lowest point is the lip edge at z 0.32. |
| — | V plates ran into the chassis rails and endcaps (x 4.88..5.5) | (±4.88..±5.5, -8.33..-3.74, 2.35-2.6) | Plate outer edge trimmed to x ±4.85; bolt holes moved to x ±4.6. |

**User design change (folded in):**
- The outer V axle on each side is gone. It is replaced by a printed guide wall along the same V line: smooth face 1.3 in off the axle line, rounded ends, captured between the V plates, and a TPU nose at the front.
- The V belt now spans the two remaining powered axles.
- This also removed the outer-wheel clashes with the C-rails, U-channel endcaps and drive axle.

**COTS changes:**
- Deleted 19 instances: 12 intake wheels, 4 bearings, 2 24T pulleys, and 1 lift roller.
- Deleted 2 orphaned concept-part instances (outer V axles).
- Suppressed 6 placeholder instances: rear pulleys, idlers and the servo shaft.
- Inserted 5 × REV-41-1668 12T GT2 pulleys and 2 guide walls.

## Remaining: frame vs concept (deferred until the mecanum base is in CAD)

**User decision: do not change the frame or work around it.** Every item below is the old tank Drivetrain or Superstructure inside space the agreed ball path needs. The mecanum-era frame must keep these envelopes clear.

**Ball-path keep-out envelopes the new frame must leave open:**
- **Intake zone:** x -4.85..4.85, y -9.3..-3.7, z 0..3.3. This holds the V plates, axles, wheels, guide walls and V belts.
- **V right-angle drives:** x ±2.7..±4.95, y -6.75..-4.9, z 3.4..6.1.
- **Lift zone:** x -2.6..2.6, y -6.0..-2.3, z 0.3..6.2. The ramp lip is at z 0.32 and the rollers reach z 5.8.
- **Slide/indexer zone:** x -2.0..2.0, from y -3.7 to 5.6.
  - It runs from 0.2 in below the 30° slide surface to 4.0 in above it.
  - The slide surface is about z 1.9 at y -1.3 and z 5.9 at y 5.6.
- **Motor paths:**
  - Intake motor: x -4.8..-3.1, y -3.9..0.3, z 3.8..5.4.
  - Indexer motor: x 2.9..4.6, y -2.5..1.7, z 4.2..5.8 (v9: raised 0.30 with the front belt axle).
- **Shooter:** the plates sit at x ±2.25..±2.5, y 1.1..8.6, z ≥ 6.5. The mount brackets rest at z 6.75.

**Flagged frame members (old robot):**

| Frame member (sub-assembly) | Location (x, y, z) | Hits | Clearance needed |
|---|---|---|---|
| ~~15 mm cross extrusion, front lower (Drivetrain, "15mm Extrusion <2>")~~ **RESOLVED by removal (v8)** | -4.88..4.88, -4.95..-4.21, 1.15..1.89 | (was) V throat wheels, ball 2 at the throat | Nothing below z 3.3 in the intake zone |
| ~~15 mm cross extrusion, front upper (Drivetrain, "15mm Extrusion <1>")~~ **RESOLVED by removal (v8)** | -4.88..4.88, -4.48..-3.74, 1.97..2.71 | (was) V throat axles, V plates, V belts, 24T pulleys, ball 2 | Same |
| 45×15 C-channel 248 mm cross (Drivetrain) | -4.88..4.88, -2.48..-1.89, 0.89..2.66 | Lift ramp, slide walls L/R, ball 2 | Nothing below the slide envelope at \|x\| < 2.0 |
| 45×15 C-channel 408 mm side rails + U endcaps (Drivetrain, tank drive rails) | ±4.88..±5.47, -8.33..7.74, 0.89..2.66 | None in the v8 re-check | Rail inner face at \|x\| ≥ 4.9 below z 3.3 is fine |
| Drive axle (5 mm hex) + shaft collar (tank-specific, both sides) | ±4.55..±4.72, -6.22..-5.71, 1.8..2.03 (overlap) | Outer V-axle top wheel rim (L and R) | Tank-only; mecanum removes it |
| ~~Front lap corner brackets (Drivetrain, 4)~~ **RESOLVED by removal (v8)** | ±3.79..±4.88, -4.47..-3.26, 0.89..2.43 | (was) V top plates | Same as the intake zone |
| Lap corner brackets at the crossbar/beam joints (Superstructure) | x 2.9..3.9, -0.5..0.04 and 0.75..1.15; y -2.54..-1.55; z 3.54..4.72 | Indexer motor and 90° gearbox, lift side plate R, lift-to-slide spacer R, indexer belt R, ball 3 | Lift zone, slide envelope, indexer motor path |
| 15 mm crossbar (Superstructure) | -4.29..4.29, -3.23..-2.64, 3.52..4.11 | Lift side plates, lift-to-slide spacers, slide walls, indexer belts, intake motor, indexer gearbox | Lift zone and slide envelope |
| Centerline 15 mm beam (Superstructure) | -0.53..0.06, -3.23..7.74, 4.11..4.70 | Slide polycarb, belt axle, lift roller 2, balls 3 and 4 | Slide envelope |
| Side 15 mm beam (Superstructure) | 3.37..3.96, -3.23..7.74, 4.11..4.70 | Indexer motor and gearbox, belt axle extension | Indexer motor path |
| 120 mm posts (Superstructure) | ±4.29..±4.88, -3.23..-2.64, 1.32..6.04 | Intake and indexer motor gearboxes, belt axle extension | Motor paths |
| Polycarbonate grid sheet (Superstructure) | 0.06..3.37, -3.09..7.81, 2.72..6.64 | Slide, right slide wall, indexer belt R, lift plate R, shooter plate R, ball 3 | Slide envelope |
| Rear 15 mm extrusions (Superstructure) | ±2.25..±2.5, 7.74..8.33, 6.5..6.63 | Shooter side plates (0.13 in) | Shooter plates need z ≥ 6.5 clear at y 7.7..8.6 |

**Humans will place (not issues):**
- The 12 V battery (x -3.34..0.24, y -1.9..3.9, z 0.89..1.79) currently sits under the ramp and slide start.
- The control hub stack (REV-31-1152, x -5.47..-1.42, y -2.48..3.15, z 2.66..3.82) currently sits in the left slide wall.
- Both go wherever the mecanum layout leaves room.

## v8: front cross-extrusions removed (user-approved exception), frame re-check

**What was suppressed** (Drivetrain eid 5abd6d1937409f9b01d59a6a, suppressed, not deleted, so it can be reversed). Because the original top assembly uses the same Drivetrain, the change shows up there too.
- "15mm Extrusion <1>" (front upper, center y -4.11, z 2.34) and "15mm Extrusion <2>" (front lower, center y -4.58, z 1.52). Both are 248 mm long, x -4.88..4.88, and match the two clash-report rows.
- The hardware whose only job was attaching them, 32 instances. Each was found by evCollision contact with the extrusion envelopes:
  - 4 × 15mm Plastic Lap Corner Bracket <1>-<4> (extrusion-to-rail)
  - 4 × M3x16 <9>-<12> with nuts <110>, <111>, <114>, <116> (bracket to rail)
  - 4 × M3x8 <152>-<155> with nuts <112>, <113>, <115>, <117> (bracket to extrusion)
  - 4 × M3x8 <1>-<4> with nuts <1>, <2>, <5>, <6> (in the extrusions at x ±4.57)
  - 2 × M3x16 <1>, <2> with nuts <3>, <4> (in the extrusions at x -1.42; they may have held something from the Intake sub-assembly in the top assembly)
- **Not** suppressed: M3x8 <75>/<104> at x ±4.8, y -4.55. They hold the 40 mm standoffs to the rails.
- The Drivetrain has no mates, only one rigid "Group 1", so no mates needed suppressing.
- **Regeneration check:** Drivetrain "Group 1" is OK and the top assembly "Group 1" is OK. The Concept assembly has no mate features.

**Re-check method:** the same as before.
- Flattened Parasolid export 5 imported with the standard importForeign feature into scratch "Clash check 4 (Claude)": 1,369 bodies, which is 32 fewer than export 4 taken right after the extrusions were suppressed.
- Ran evCollision for concept and COTS tools against frame targets. Fasteners were excluded, as were HUB/TREAD and the servo (mesh too heavy for the eval timeout). ABUT_* results were ignored.
- Overlap boxes in the table are bounding-box intersections (no booleans this time).

**Result:** nothing in the intake zone hits the frame any more, apart from the tank drive axle and collar against the outer V top-wheel rims. The remaining frame clashes are the unstruck rows in the table above, plus the battery and control hub (team places those).

**Bracing after removal:**
- The only Drivetrain member tying the two side pods together ahead of the superstructure is the 248 mm C-channel at y -2.48..-1.89. That is about 6 in behind the rail front ends (y -8.33).
- The Superstructure crossbar (y about -2.9, z 3.5..4.1) on the two 120 mm posts adds a second tie at nearly the same y.
- So the front ~6 in of each pod is now a cantilever with no cross tie. Each tank pod is a boxed double rail, so it is stiff on its own. A hit on a front corner, though, now loads the 248 mm channel joints in bending/twist instead of being shared with a front cross member.
- **Suggestion only, not added:** a front "arch" over the intake mouth. One 248 mm 15 mm extrusion at y about -8.0, bottom at z ≥ 3.4, on two short uprights or 90° brackets bolted to the tops of the rail front ends (x ±4.88..±5.47).
  - It clears the intake zone (z ≤ 3.3), the V right-angle drives (y ≥ -6.75) and the lift zone.
  - It sits about 0.6 in above a floor ball (2.8 in).

## v9: ball-path clearances (hood, flywheel, indexer belts), Dec 1 2026

**Why:** a center-plane section showed the ball pinched between the slide and the flywheel before the hood, a 0.40 in squeeze in the hood, and belts squeezing 0.38 in. The Pollen is firm (user correction), so the squeeze has to come from the tread and belt. The squeeze rules are in HANDOFF.md under Design.

**Measured** with FeatureScript in the concept Part Studio (evDistance, evRaycast from the flywheel axis, and a 0.01 in ball-centre scan) plus the real COTS placements. Inches.

| | Before (v8) | After (v9) |
|---|---|---|
| a. Slide to tread | 2.40 (the slide was tangent to the hood circle, so the ball touched the tread 1.55 in before the hood) | 2.86 minimum, from the polycarb end to the tread; the ball meets the tread only inside the hood lead-in |
| b. Hood gap, entry / middle / exit (−60° / −15° / 44°) | 2.40 / 2.40 / 2.40, squeeze 0.40 | 2.72 / 2.72 / 2.72, squeeze 0.08 (2 mm); lead-in ramps 0 → 0.08 (2.79 at −70°); tunable ±0.12 in (gap 2.60-2.84) |
| c. Real flywheel (REV-41-1267 HUB + TREAD) | 0.984 W (x ±0.492), tread Ø 3.543 | same |
| c. Lateral clearance to the wheel | belts 0.26, real 12T pulleys 0.21, stub shafts 0.23, bosses 0.81 | same (no lateral moves needed) |
| d. Belt run to slide | 2.20, squeeze at x 0.75 = 0.38 | 2.46, squeeze at x 0.75 = 0.12 (3 mm); 3-D overlap at the belt edge 0.10 |
| e. Handoff, measured along the slide from the tangent point E | flywheel first contact −1.55, belt last contact ≈ 0.00, so both act on the ball for 1.55 in | flywheel first contact −0.70, belt last contact −0.41: 0.29 overlap, no undriven gap |

**What moved:**
- **FeatureScript (v9):**
  - The flywheel axis is derived from the hood gap, so the slide line stays fixed.
  - The polycarb ends 2.86 from the tread.
  - A straight lead-in (walls ±115°) is unioned into the hood entry tube; the part ID was kept.
  - Radial ±0.12 tuning slots were added to the entry mount tabs and both pivot arms.
  - The rear pulley position is computed from the handoff, and the front belt axle moved 0.15 in back along the slide.
  - The lift-to-slide spacers moved to y −2.70..−2.35, z 3.70..4.35, clear of the raised belt axle.
  - Feature parameters: beltGap 2.2 → 2.46 and hoodGap 2.4 → 2.72.
- **COTS moved (world translation):**
  - +0.3695 z: flywheel HUB and TREAD, both 0-stage HD Hex motors, flywheel bearings <17>/<18>, the hood servo, the servo shaft adapter and 30T <3>.
  - +0.3002 z: front belt axle bearings <19>-<22>, indexer REV-41-2080 <2> and indexer HD Hex <2>.
  - (+0.0343 y, +0.3200 z): 12T pulleys <1>/<2> and bearings <23>/<24>.

**Clash re-check (shooter and indexer region; flattened import plus evCollision):**
- Method:
  - Export 8 is a flattened Parasolid of the concept assembly. The frame and the intake/lift COTS were temporarily suppressed to keep the import under the 30 s eval limit, then restored. The full-robot export 6 timed out on every eval.
  - It was imported into "Clash check 5 (Claude)", with importForeign flatten = true.
  - evCollision ran in two tool groups: (1) rear pulleys, stubs, bosses, belts and the front-axle bearings; (2) hood, polycarb, flywheel, motors, servo gear and spacers. The gearbox internals were checked separately. HUB/TREAD were checked with evDistance.
- **Result: 0 new real clashes.** The remaining contacts are expected fits:
  - shafts in bearings, bosses and pulleys
  - bearings in the walls, lift plates and shooter plates
  - the belt axle into the indexer REV-41-2080
  - the 30T/rack mesh and the adapter in the 30T
  - the rack and the exit tube on the pivot arms
  - the mount tabs integral with the entry tube
  - balls against the belts (3 mm) and the hood (2 mm)
- Real-wheel distances:
  - The TREAD clears the belts by 0.258, the 12T pulleys by 0.218, the stub shafts by 0.274, the bosses by 0.808, the hood tubes by 0.828 and the cross braces by 0.178.
  - The front belt axle clears lift roller 2 by 0.135.
  - The lift-to-slide spacers no longer touch the belt axle.
- **Pre-existing (unchanged by v9; motor and plate moved together):** the 0-stage HD Hex motor face/pilot reaches x ±2.40, so it sits 0.10 in into the shooter side plates (bbox y 2.74-4.26 about the axle). The plate needs a counterbore, or the motor needs 0.10 in of spacing.
- **Size (start):** 16.54 W × 17.87 L × 13.94 H.
  - H is the hood exit tube at its +12° top stop (4.732 × sin 57° above the axle at z 9.97). It is 13.32 at mid travel.
  - W and L are unchanged.
- **Screenshots:** /tmp/onshape-cad/v9/section-x0-right.png (x > 0 removed in the scratch studio), assembly-right.png and concept-partstudio-right.png.
- **Not changed or still open:**
  - Belt compliance (sprung rear pulley or compliant backing) is flagged, not modeled.
  - In side view the 12T rear pulleys still overlap the wheel outline; they are 0.218 in clear laterally.
  - The hood exit/entry arc gap at full tilt is unchanged.

## Final re-check (export 3, concept and COTS only, frame excluded per the user decision)

- **Result:** 0 real clashes in the four non-frame categories (printed-printed, printed-COTS, COTS-COTS, ball path vs concept parts).
- **Remaining contacts, all expected fits:**
  - shafts through plates, bearings and pulley hubs
  - belts on pulleys
  - 30T/60T and rack/pinion meshes
  - the HD Hex output shaft through the shooter plate bearing (0.0013 in³)
  - the servo spline inside the adapter and pinion hub
  - the hood mount tabs printed integral with the entry tube
  - the pivot arms carrying the exit tube
  - the rack integral with the right arm
- **Not run through evCollision** because the meshes are too heavy for the eval timeout: the REV grip wheel (HUB/TREAD) and the servo body.
  - Checked by geometry instead: the servo body starts at x 2.66, outside the right plate (2.25..2.5); its spline sits in the pinion hole.
  - The grip wheel (x ±0.49) is clear of the hood tubes (inner radius 4.17 about the axle).

## Size (start configuration, re-measured on export 3)
- **Whole assembly:** 16.54 W × 17.87 L × 13.30 H.
  - W is the old tank frame.
  - L runs from the TPU noses at y -9.27 to the shooter plates at y 8.6.
  - H is the hood at its top stop; it is 12.72 at mid travel.
- **Concept alone:** 11.6 W.
