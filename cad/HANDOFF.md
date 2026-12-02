# BIOBUZZ concept CAD: agent handoff

Read this first. It replaces any earlier agent context.

## Hard rules
- **Onshape access:** use ONLY the Onshape MCP tools: onshape-hedless, onshape-altendky (its onshape_api_call is fine; it is MCP), and onshape-featurescript.
  - Never use Python, curl or urllib against the Onshape API, and never read Onshape keys from the Keychain.
  - A hook blocks those anyway.
  - If an MCP server is down or can't do something, STOP and report. Don't work around it.
- **What you may change:** never modify or delete the original robot elements (Drivetrain, Intake, Superstructure, Feeder, Launcher, Pollen Pusher and their Part Studios). Only edit the Claude concept elements and COTS instances in the concept assembly. Don't delete the user's COTS tabs.
- **USER-APPROVED EXCEPTION (v8, Dec 1 2026):** the user had the two front 15 mm cross-extrusions removed from the Drivetrain.
  - "15mm Extrusion <1>" and "<2>" plus their 32 attaching brackets, screws and nuts are SUPPRESSED (not deleted) in Drivetrain eid 5abd6d1937409f9b01d59a6a. This also affects the original top assembly.
  - The full list is in cad/clash-report.md under "v8". Unsuppress them to restore.
  - No other frame change is approved.
- **API budget:** the account allows 2,500 Onshape API requests per year; 1,384 were used as of Dec 1 2026 (after the v9 pass, which used 249; test_feature and put_featurescript each cost several requests, and full-robot import evals that time out still count). Be efficient: batch geometry in FeatureScript and avoid per-part loops of API calls where one FeatureScript evaluation can do it.
- **Moving COTS instances:** hedless get_assembly_positions does NOT list instances from other documents (motors, bearings, gearboxes, servo, intake wheels). For their transforms, call altendky getAssemblyDefinition: it is about 860 kB, so the harness saves it to a file. Parse that locally (rootAssembly.occurrences with a path of length 1; the transform is in metres). hedless transform_instance translates in world inches.
- **Feature parameters:** the Part Studio feature keeps its own beltGap/hoodGap values; changing the FeatureScript defaults does not change them. Update them with altendky updatePartStudioFeature (feature id Fulu4WpW9BQive2_0). The namespace microversion follows put_featurescript automatically.

## Document
- **Document:** did a7283ed846f1bec49e131d0b, workspace wid 3a772fc3da0621c75bdd479d (Main).
- **Concept assembly "Concept v1 (Claude)":** eid dda4117da9647f32e2e535a8.
  - Contains the Drivetrain and Superstructure sub-assemblies at their original transforms, the concept Part Studio, and about 70 COTS instances.
- **Concept Part Studio "Concept v1 (Claude)":** eid 876036ffb568c84ee775586d. It holds one custom feature, "BIOBUZZ Concept v1".
  - Parameters include the V half-angle, center gap, belt gap, hood gap, hood end angle, show phantom balls, and show COTS placeholders.
- **Feature Studio "Concept v1 feature (Claude)":** eid 9d36e10939661ced9851cc89. This is the source of truth for all printed and placeholder geometry. Read it with get_featurescript before editing.
- **Original robot top assembly:** eid f2a0a1401be43bd86b390bd3.
  - Drivetrain eid 5abd6d1937409f9b01d59a6a, Superstructure eid cc70399dbb2652c896ac3452. They are still the OLD tank chassis; a mecanum base is coming.
- **COTS tabs** inserted by the user with FRCDesignApp:
  - REV-41-2080 90° gearbox (STEP import)
  - REV-41-1328 servo shaft adapter
  - REV-41-1332 30T gear
  - REV-41-1669 24T pulley
  - 48T pulley: an EMPTY assembly that the user must re-insert
  - REV-41-1267 grip wheel
- **COTS from FRCDesignApp library documents:** HD Hex motors, the goBILDA servo, and the intake wheel.
- **12T GT2 pulley REV-41-1668:**
  - Imported as the translated blob "REV-41-1668 12T GT2 pulley" (eid c90be7deb0a90be778ea0a60) and the Part Studio "REV-41-1668 12T GT2 pulley" (eid 11d0a99430824d629f803b1b, part JFD).
  - Five instances in the concept assembly: the 2 rear indexer pulleys, the 2 V-belt idlers and the lift-link idler.
  - The placeholder parts for those five, plus the servo output shaft, are suppressed in the assembly (still in the FeatureScript).
- **Clash check:** see cad/clash-report.md.

## Coordinates
Inches. Front (intake end) is -Y, Z = floor, X is left/right.

## Design (agreed with the user; don't change without asking)
- **Ball path:** Pollen 2.8 in, firm. The path runs up the robot centerline in this order:
  1. V intake: vertical axles, SWYFT 2.5 in wheels, 2.4 in center gap.
     - v6 user change: 2 powered axles per side. The old outer axle is replaced by a printed guide wall with a smooth face, rounded ends and a TPU nose, captured between the V plates.
     - Wheels interleave: the throat axle carries 1 wheel at z 1.45; the outer axle carries 2 wheels at z 0.85 and 2.05.
     - The V belt spans the two axles.
  2. 2 horizontal lift axles up a printed ramp.
  3. A 30° polycarb slide with 2 indexer belts (0.5 in wide, 1.5 in apart) pinching the ball against the polycarb.
  4. A 90 mm flywheel (1 grip wheel; the belts pass either side of it) with a rounded tube hood. The hood is a fixed entry tube plus a pivoting exit tube, ±12° travel, driven by a rack and a 30T pinion on a goBILDA 2000-0025-0002 servo.
  5. The ball launches FORWARD over the intake.
- **Squeeze rules (user, Dec 1 2026; v9). The Pollen is a FIRM plastic ball (whiffle-ball-like) and barely compresses. Squeeze must come from the compliant parts (wheel tread, belt), never from the ball.** Team data: shooter about 1 mm, transfer 3-4 mm, intake about 5 mm.
  - **Hood/shooter:** default 2 mm (0.08 in), so the gap from tread to hood inner surface is 2.72 in. It stays constant from the end of the lead-in to the exit. It must be adjustable over 0.5-5 mm (gap 2.60-2.78) with slots or shims. v9 has ±0.12 in radial slots in the entry-tube mount tabs and pivot arms.
  - **Indexer belts (transfer):** 3 mm (0.12 in) at the belt's x offset. Ball height above the slide at x ±0.75 is 1.4 + sqrt(1.4² − 0.75²) = 2.582, so the belt gap is 2.46. The belts need compliance (a sprung or slotted rear pulley mount, or a compliant backing) so an oversized ball does not stall the motor. Not modeled yet; flagged.
  - **Intake:** unchanged, 2.4 in wheel-to-wheel gap (5 mm per side; the 30A SWYFT wheels absorb it).
  - **No early pinch:** at least 2.85 in from slide to tread before the hood entry (v9: the polycarb ends 2.86 from the tread). The ball meets the tread only inside the hood, in a straight lead-in where the squeeze ramps from 0 to 2 mm.
  - **Handoff:** the belts keep driving the ball until the flywheel has it. Overlap is at most 0.5 in of travel, with no undriven gap (v9: 0.29).
  - **Lateral:** at least 0.10 in between the real REV-41-1267 wheel (0.984 wide, x ±0.492) and the belts, pulleys and bosses (v9: 0.21 minimum).
- **v9 geometry (FeatureScript):** the slide line is fixed. The flywheel axis is at (y 3.5, z 9.6 + (hoodGap − 2.4)/cos30) = (3.5, 9.97). The polycarb ends at y 4.83. A straight hood lead-in (same tube section, walls trimmed to ±115°) is unioned into "Hood entry tube".
  - The 48T front belt axle is at (−2.92, 5.02), 0.15 in further back along the slide, which keeps it 0.11 in clear of lift roller 2.
  - The 12T rear pulleys are at (3.51, 7.96). They are placed so the belt lets go 0.3 in after the flywheel first touches the ball.
- **Motors, 8 of 8 (rule cap):** 4 mecanum drive, 2 flywheel HD Hex 1:1, intake HD Hex 5:1, indexer HD Hex 3:1.
  - The intake and indexer motors each go through a REV 90° gearbox.
  - The indexer MUST stay on its own motor (user decision).
- **Ball speeds rise at each handoff:**
  - V about 68 in/s: 30T driving 60T, a 2:1 reduction.
  - Lift about 79 in/s.
  - Indexer about 92-94 in/s: 48T front pulleys.
  - Belts are GT2 3 mm, not chain.
- **Size:**
  - Start: ≤ 18 x 18 x 18 in. Current (v9): 16.54 W x 17.87 L x 13.94 H.
    - W is set by the old tank frame; the concept alone is 11.6 W.
    - H is the hood at its top stop; it is 13.32 at mid travel. v9 raised the flywheel axis 0.37 in.
  - After the start: ≤ 18 x 24 x 29 in.
  - Re-check after any change that moves geometry outward.
- **Durability:** bearings on both ends of shafts, no load-bearing zip ties, bolt-on tabs on the extrusion, bearing bosses for the hood pivot, TPU bumpers.

## Known open issues
- **Frame clashes are deferred until the mecanum base is in CAD (user decision).**
  - The old Drivetrain and Superstructure members sit in the ball path and the motor paths: the 248 mm C-channel cross (the front cross-extrusions are now suppressed, v8), the superstructure crossbar, posts, centerline and side beams, and the polycarb sheet.
  - Do not change, copy or work around the frame.
  - cad/clash-report.md lists each member with its location, and the keep-out envelopes the new frame must leave open.
  - The battery and control hub are placed by the team (not issues).
- **Non-frame clashes:** none real after the v6 pass. Expected fits remain: shafts in bores, bearings in pockets, belts on pulleys, gear meshes, and balls compressed by wheels and belts.
- **COTS counts after v6:**
  - Compliant intake wheels: 9 (V intake 6, lift rollers 3).
  - REV short through-bore bearings in the concept: 20.
  - REV 24T GT2 pulleys: 6.
  - REV 12T GT2 pulleys: 5.
- **Scratch elements to delete by hand.** The API returned 403 on element delete.
  - The v6 scratch elements (Clash check 1-3, the import Feature Studio, export blobs 1-3) were gone from the document by v8.
  - New in v8:
    - Part Studio "Clash check 4 (Claude)" (eid ff62ceec3a3b82b680e7d6cd). It holds one importForeign feature, now pointing at export 5; reuse it by updating that feature's foreignId.
    - Blob "Clash check export 4 (Claude).x_t" (eid ec5c517079ae3409a62b8340)
    - Blob "Clash check export 5 (Claude).x_t" (eid b49f17495cf604a199f67151)
  - To reuse the Part Studio, get the foreignId from getElementsInDocument (field foreignDataId).
  - addPartStudioFeature and updatePartStudioFeature with a big import time out at 30 s but still apply. Check the features before retrying, or you get duplicates.
- v9 (Dec 1 2026), scratch elements to delete by hand:
  - Part Studio "Clash check 5 (Claude)" (eid f20c032f235c66f96e63d596).
    - It holds importForeign feature FjSqheB7tnco9oR_0 (flatten = true; it MUST be true, or multi-instance COTS import only once). It points at export 8.
    - It also holds a sketch plus an extrude-remove "Section cut x>0" (F6UFh69LXnxvm81_130, FWLwh5wdJupisme_130) used for the center-plane screenshot. Delete or suppress those two before reusing the studio for clash checks.
  - Blobs:
    - "Clash check export 6 (Claude).x_t" (eid 95b4d547329dd65a34026202): the full robot.
    - "Clash check export 7 concept only (Claude).x_t" (eid 185e73d504a1dec7aba433cb)
    - "Clash check export 8 shooter-indexer (Claude).x_t" (eid 2482750cbe426147e144fc0c)
  - The v8 scratch elements (Clash check 4, exports 4 and 5) were already gone.
  - **Lesson:** a flattened full-robot import (export 6) takes more than 30 s to regenerate, so every eval times out. Export 8 was made with altendky "modify" suppressionStates.
    - Before the export, it temporarily suppressed the Drivetrain, the Superstructure, the intake and lift COTS, and the servo in the concept assembly; they were unsuppressed right after.
    - Even then, evCollision over all ~75 region bodies timed out. Run it in groups of about 10-25 tools, and use evDistance for HUB/TREAD.
- v9 open item: indexer belt compliance (sprung rear pulley mount or compliant backing) is not modeled.
- The servo now sits 0.2 in off the right shooter plate (needs spacers). The pinion runs in a 1.12 in hole through that plate.
- The path holds 5-6 balls; the rule (G407) caps it at 4. Not yet addressed; ask first.
- The hood exit/entry tubes leave an arc gap at full tilt; overlapping tubes are preferred. Not yet addressed.
- 48T pulley tab is still an empty assembly (user must re-insert).
