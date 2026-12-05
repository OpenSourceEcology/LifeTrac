# LifeTrac v25 OpenSCAD: Full Code Review, December 2026

**Reviewer:** Claude Opus 5.5 (Claude Code)
**Date:** 2026-12-04
**Scope:** all 59 `.scad` files under [DESIGN-STRUCTURAL/](../../DESIGN-STRUCTURAL/) (the model, parts, jigs, analysis, test files and the drawings' `hardware.scad`), the collision-check tool, the structural-analysis and part-drawing pipelines, and the CI workflows that run them
**Previous SCAD review:** [2026-09-25_v25_OpenSCAD_Full_Review_Claude_v1_0.md](2026-09-25_v25_OpenSCAD_Full_Review_Claude_v1_0.md). Its links into `lifetrac_v25.scad` past about line 700 now point 400 to 440 lines too far down, because [#136](https://github.com/OpenSourceEcology/LifeTrac/pull/136) moved the old analysis block out of that file. This review links current lines.

### What changed since the September review

No `.scad` file has changed since 2026-09-27, when the September review ([#133](https://github.com/OpenSourceEcology/LifeTrac/pull/133)) and the analysis rebuild ([#136](https://github.com/OpenSourceEcology/LifeTrac/pull/136)) merged. Since then the part-drawing pipeline ([DESIGN-STRUCTURAL/drawings/](../../DESIGN-STRUCTURAL/drawings/)) has been producing PDF and DXF drawings from the model, and it prints seven model issues, on 14 drawings, as CHECK BEFORE MAKING notes ([CHECKS.md](../../DESIGN-STRUCTURAL/drawings/generated/CHECKS.md)). None of those is fixed in the model yet.

So this review does three things:

1. It re-checks every open September finding against the current code (section 2). All of them are still open. One jig include that September left alone has been fixed since.
2. It adds a **part-by-part interference check** across the motion envelope, which the repo's group-level collision check can't do (sections 3 and 4). It finds interferences that make parts impossible to make or assemble as drawn, while CI stays green.
3. It checks the analysis inputs against the model's own geometry (section 4).

New findings are numbered X1–X10 (interferences), S1–S6 (analysis, CI and tooling) and C7–C12 (clean-up, continuing September's C1–C6). Part numbers such as P4, R1 or U1 are the drawing numbers from [parts_manifest.yaml](../../DESIGN-STRUCTURAL/drawings/parts_manifest.yaml). September's findings are cited as "September's P10" and so on, because September's P- and U-numbers are findings, not parts.

---

## 0. How this review was done

- **Compiled all 59 files** with OpenSCAD 2021.01, the version CI installs, using `openscad -o file.echo`. In 2021.01 OpenSCAD's `WARNING:` lines go into the echo file, not stderr, so they were counted there. Only lines that start with `WARNING:` count: the model's own warnings are `ECHO` lines.
- **Per-part interference check.** The repo's collision check ([issue #119](https://github.com/OpenSourceEcology/LifeTrac/issues/119)) renders whole groups (frame, arms, bucket, hydraulics, wheels, platform) and measures the overlap between pairs of groups. It can't see an interference inside a group, and its budgets absorb any overlap the model already had when they were set. So I exported the evaluated CSG tree (`openscad -o model.csg`, about 0.3 s), split it into its leaf parts (293 in the main assembly), rendered each distinct part once in its own frame, placed it with its accumulated transform, and measured the exact intersection volume of every pair of parts whose bounding boxes overlap (manifold3d). Poses, set with `-D ARM_LIFT_ANGLE=… -D BUCKET_TILT_ANGLE=… -D platform_fold_angle=…`:
  - 17 arm and bucket poses: arm −27.7°, 0°, 25° and 49.4°, each with the bucket at −94.4°, −45°, 0° and +40° relative to the arm, plus the +50° curl stop with the arms down
  - 7 more poses around the arms-down, full-dump corner (arm −27.7° with the bucket at −65°, −75° and −85°; arm −20° at −80° and −94.4°; arm −14.8° and −10° at −94.4°)
  - the platform at 0° (stowed), 30°, 60° and 90° (deployed), with the arms fully down and fully up
  - the UTU variant (`lifetrac_v25_UTU.scad`) at its default pose
- **Classification.** Each pose gives about 230 overlapping pairs. I set aside the overlaps that are intended: the rod inside the barrel and the other parts inside one hydraulic cylinder, the weld beads (drawn in red), and the internals of the motors and bearings. I traced each remaining pair to the code that places it. A pair is reported as a finding when it means a part can't be made or assembled as drawn. Modelling duplicates, such as two pins drawn in the same hole, are listed under clean-up (C7).
- **Ran the repo collision check** (`tools/collision-check/collision_check.py`) locally: PASS, 35 of 35 poses, no failures. S1 explains why both results are true.
- **Mass check.** Re-ran the structural analysis with `-D AN_MASS_FRAME=…` and `-D AN_MASS_BUCKET=…` set to the steel masses that the drawing pipeline computes from the same geometry ([bom.csv](../../DESIGN-STRUCTURAL/drawings/generated/bom.csv)).
- **CI status** from the GitHub Actions API: the latest runs of each OpenSCAD workflow on `main` (2026-10-18).

The interference scripts are scratch tools and aren't part of this pull request. S1 suggests folding the method into the collision-check tool.

### 0.1 Compile/evaluate results

| File group | Result |
|---|---|
| `lifetrac_v25.scad` | 0 OpenSCAD warnings. 563 echo lines: 180 `BOM_PART` markers that the drawings need, four `COLLISION_*` lines for the collision check, the structural-analysis table, and the model's own `WARNING: Wheels will NOT touch ground` and `SAFE? NO` (B3, B1b) |
| `lifetrac_v25_UTU.scad` | 0 warnings, 340 echo lines |
| `lifetrac_v25_params.scad`, `modules/*` (6 files), `parts/**` (38 files), `cnclayout.scad`, `cnclayout_simple_outlines_backup.scad`, `export_for_cnc.scad` | 0 warnings |
| Jigs (5 files) | **0 warnings.** `pivot_welding_jig.scad`, which September left alone on purpose, now includes `../lifetrac_v25_params.scad` |
| `analysis/structural_analysis.scad`, opened on its own | 81,721 warnings. The file is meant to be included by the main file, and works there (S4) |
| `drawings/hardware.scad` | 0 warnings |
| `test_cylinder_sizing.scad` | 49 warnings, unchanged (it uses variables that no longer exist) |
| `test_params_v3.scad` | 1 warning, unchanged |

---

## 1. Executive summary

The model hasn't changed since September, so September's picture still holds. The solvers still design around a wheel that isn't drawn (B3), the same quantity is still defined in several places (B2, B6–B8), and the self-checks still print failures without failing anything (B1). Section 2 tracks those findings.

What this review adds is the part-level view. CI's collision check passes, but at the level of single parts the assembly has real interferences, places where two pieces of steel are drawn in the same space:

1. **The back stiffener plate can't be installed** (X1). It runs straight through both inner side panels, which the drawings already warn about. It and its A1/A2 angles also sit exactly where the lift cylinders' base ends are: 42–46 cm³ of each cylinder's base clevis is inside them, in every pose.
2. **Every hydraulic joint is drawn clevis to clevis** (X2). Each cylinder end is a two-ear clevis, and each mount is also a clevis: a U-lug, a pair of arm plates, a pair of side panels. At the lift-cylinder rod end the 61 mm clevis is wider than the 50.8 mm gap between the arm plates, so its ears are inside the plates. At the bucket-cylinder base the lug's walls are inside the cylinder's ears. The end types have to be chosen before the cylinders can be ordered.
3. **The bucket cylinders' base ends cut through the bottom wall of the T3 cross beam** in every pose, and the barrels do too in every pose except full dump (X3).
4. **The bucket's plates overlap** (X4). Both side plates are drawn 6.35 mm off, so the right one sits inside the bucket, and the cutting edge is drawn as an 80 mm upright bar inside the front 19 mm of the bottom plate.
5. **Smaller fit problems.** The lift-cylinder base pin R1 is too short for its cotter pins (X5). The bottom angle segments run through the front UWU motor flanges and into the front corner angles (X6), a physical consequence of September's P10. The platform's stowed lock pin goes into solid steel, 75 mm above the end of the folded arm (X7).
6. **In the UTU variant** the drive motor is drawn inside the inner wall panel, the inner idler bearings inside their plates, and the 41-link track chain has two inner links on top of each other at its closure (X9).

**Why CI is green (S1).** The collision check's per-pair budgets were calibrated from the overlap the model already had, so they contain these collisions. For example, the 590 cm³ frame/wheels budget is three modelling errors (the UWU motors drawn 3 mm into their plates, the bottom angles through the motor flanges, and the shafts through blind bearing holes) plus a 79 cm³ margin. The check also never looks inside a group (X1's plate and panels, X4's bucket plates), and it renders the platform at one fold angle only (X7).

**On the analysis (S2).** The stability check assumes a 350 kg frame. The drawing pipeline computes 571 kg of frame steel from the same model. With the model's own masses, the rated operating capacity rises from 92 kg to about 151 kg. That doesn't change the conclusion, that the machine is light and short for its reach, but the published figure should come from the geometry.

Most of the fixes are a few lines each (section 6). Two need a design decision first: the cylinder end types (X2), and how the back stiffener clears the cylinders and the panels (X1).

---

## 2. Status of the 2026-09-25 findings

No `.scad` file has changed since 2026-09-27, so a finding that was open then is open now. I re-checked a sample of each kind against the current code; the evidence column gives the current location.

| Finding | Status | Evidence (current code and output) |
|---|---|---|
| Fixed with the September review: B1a, P1, P3, P4, the two jig includes, `generate-part-svgs.yml`, `openscad-structural-analysis.yml`, the README warning | **Still fixed** | Part-SVG and structural-analysis jobs green on `main` (2026-10-18) |
| B4, B5: analysis rebuilt in #136 | **Fixed, with 8 known failures** | `OVERALL: no new failures; 8 known issues`. Rated operating capacity 92 kg. The mass inputs disagree with the geometry (S2) |
| `pivot_welding_jig.scad` include (left alone in September) | **Fixed since** | Line 1 includes `../lifetrac_v25_params.scad`; 0 warnings |
| B1b: bucket-cylinder parallelism | Open | `Angle from parallel at limit: 5.20451` and `SAFE? NO` |
| B1c: self-checks don't fail | Open | Same echoes; no `--hardwarnings`, no `assert` (S3) |
| B2: two values of `CROSS_BEAM_2_POS` | Open | [params:1036](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L1036) `ARM_TIP_X * 0.95` against [main:173](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L173) `ARM_LENGTH - 200` |
| B3: three wheel geometries | Open | `Wheel bottom clearance from ground: 58.75 mm`. `LIFT_CYL_BASE_Z` still adds the legacy `WHEEL_DIAMETER/2` ([params:587](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L587)), and the rear axle is still derived from the lift-cylinder base ([main:1429-1435](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1429-L1435)) |
| B6: lift cylinder clamped at rest | Open | `target_extension (before clamp): -1.00031`. The 30 % stroke margin is at [params:632](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L632) |
| B7: four pin sizes per joint | Open, **now measured** | Coaxial duplicate pins of 46.4 cm³ (lift base), 29.9 cm³ (bucket base) and 27.3 cm³ (bucket rod) per cylinder (C7) |
| B8: DOM 120 mm against 50.8 mm | Open | [loader_arm_v2.scad:186](../../DESIGN-STRUCTURAL/openscad/modules/loader_arm_v2.scad#L186) `h=SANDWICH_SPACING`; [params:189](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L189) |
| B9: UTU angle irons | Open | [UTU:736](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L736) |
| B10: UTU holes that don't exist | Open, **now measured** | X9 |
| B11: UTU `use <>` scoping | Open | [UTU:44](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L44) |
| B12: smaller issues | Open | `explode_distance` unused ([main:50](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L50)); `side_panel_with_holes()` dead ([main:1080](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1080)); two `bolt_hole()` and two `hex_nut()` ([main:779](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L779), [:926](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L926); [fasteners.scad:62](../../DESIGN-STRUCTURAL/openscad/modules/fasteners.scad#L62), [:117](../../DESIGN-STRUCTURAL/openscad/modules/fasteners.scad#L117)) |
| P2: CNC side panel lacks the assembly's holes | **Superseded for the drawings, open elsewhere** | The drawings call `side_panel_left_outer()` and its siblings from the main file, so their DXFs carry the holes, including the blind ones (S6). `parts/side_panel.scad`, its export wrappers and `cnclayout.scad` still lack them, so the repo has two disagreeing CNC outputs for the same plates (S6) |
| P5–P13: parts, cut lists, jigs | Open | e.g. `arm_plate();` at top level ([arm_plate.scad:23](../../DESIGN-STRUCTURAL/openscad/parts/arm_plate.scad#L23)); `parent_modules()` stub ([params:11](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L11)); A6 fallbacks ([a6:114-147](../../DESIGN-STRUCTURAL/openscad/parts/structural/angle_iron_a6_bottom_horizontal.scad#L114-L147)); T5 still empty. P10 now has a visible consequence (X6) |
| P14: bucket joint weaker than the bucket cylinders | Open | Six of the eight known failures in the analysis |
| N1–N4: CNC layout | Open | `cnclayout.scad` unchanged; see S6 |
| C1–C6, M1–M25, U1–U20 | Open | Unchanged. Hygiene counts in C10 |
| April findings (section 2 of September) | Unchanged from September | No SCAD change since |
| Stray files (September 5.6) | Open | `cnclayout_simple_outlines_backup.scad`, `test_params_v3.scad`, `openscad/temp.ipynb`, `openscad/cylinder_output.txt` |
| `generate-jig-previews.yml` push failure | Open | Fails at "Commit and push renders" on every push, latest on `main` 2026-10-18 (S5) |

---

## 3. Interferences found by the per-part check

Severity key, as in September: **Critical** means a wrong number that a fabricator or a buyer would act on. **High** means the model disagrees with itself in a way that will produce a wrong part or one that can't be assembled. **Medium** means wrong, but contained or easy to work around. **Low** means a drawing-only error.

Volumes are intersection volumes of single parts. Positions are world coordinates (X across, Y forward, Z up). Appendix A lists every pair.

### X1. The back stiffener plate passes through both inner side panels and through both lift-cylinder base ends — **High**

`back_stiffener_plate()` ([main:1981-1985](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1981-L1985)) draws one 6.35 mm plate, `TRACK_WIDTH + SANDWICH_SPACING` = 1,020 mm wide and 650 mm tall, at Y 25.4–31.75 and Z 500–1,150. Its A1/A2 angles stand on its front face (Y 31.75–82.55). Two separate problems follow:

- **It crosses both inner side panels.** The inner panels start at Y = 0 and are continuous through Y 25.4–31.75, so the plate passes through each one for its full height: 52.4 cm³ per panel. The drawings already print this on P4 ("PASSES THROUGH BOTH INNER SIDE PANELS (NO SLOT OR NOTCH)").
- **It is where the lift cylinders' base ends are.** The base pin is at Y = 50, Z = 600 (`LIFT_CYL_BASE_Y = max(50, ARM_PIVOT_Y - 150)`, [params:586-587](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_params.scad#L586-L587)). The base clevis block is `bore × 1.2` = 76.2 mm ([hydraulics.scad:93-112](../../DESIGN-STRUCTURAL/openscad/modules/hydraulics.scad#L93-L112)), so it reaches back to about Y = 12, through the plate and through the legs of both angles beside it. Per cylinder, in every pose: 19.8–21.0 cm³ in the plate, 11.1–12.6 cm³ in A1 and 10.7–12.1 cm³ in A2. This one is new: neither the drawings nor September flag it.

As drawn, P4 (1,020 × 650) and the A1/A2 angles can't be fitted at all, and with the panels notched they would still block the cylinders.

**Fix:** decide how the back of the frame is closed, then rebuild the plate to suit. Options:

- Split it into a centre plate between the inner panels and two short pieces in the sandwich gaps, and stop the gap pieces and their angles above the cylinders' base ends, which reach about Z 640 behind the pin (so start at about Z 660).
- Keep one plate between the inner panels, and let the sandwich gaps be closed by the angles alone, starting above the cylinders.
- Move the base pin forward by at least 45 mm. This changes the lift geometry, so the solver has to be re-run.

Whichever is chosen, add the R1 holes to the A1/A2 legs (September M22) and add a collision rule for frame × hydraulics that stays at the default budget once fixed.

### X2. Every hydraulic joint is drawn clevis to clevis, and two can't be assembled — **High**

`hydraulic_cylinder()` gives both ends of every cylinder a clevis: two ears with a gap between them ([hydraulics.scad:93-112](../../DESIGN-STRUCTURAL/openscad/modules/hydraulics.scad#L93-L112), [:132-153](../../DESIGN-STRUCTURAL/openscad/modules/hydraulics.scad#L132-L153)). Every mount on the machine is also a clevis. Two clevises can't take one pin unless one fits inside the other's gap or around its outside, and here neither fits at two of the four joints:

| Joint | Cylinder end as drawn | Mount as drawn | Result |
|---|---|---|---|
| Lift cylinder, rod end | Clevis 61.0 mm wide (`rod × 1.6`), 22.9 mm gap | The arm's two side plates, 50.8 mm apart | **Can't assemble.** The clevis is wider than the gap between the plates, so each ear is 5.1 mm inside an arm plate: 14.7 cm³ in each plate, every pose |
| Bucket cylinder, base end | Clevis 91.4 mm wide (`bore × 1.2`), 30.5 mm gap | U1 lug, 76.2 mm wide, walls 6.35 mm, 63.5 mm inside ([main:3500](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3500)) | **Can't assemble.** The lug's walls fall inside the cylinder's ears: 63.5–63.9 cm³ per cylinder, every pose |
| Bucket cylinder, rod end | Clevis 61.0 mm wide, 22.9 mm gap | U3 lug, 63.5 mm inside ([main:3686](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3686)) | The clevis fits inside the lug with 1.25 mm a side and grazes one wall (0.9 cm³). Four plates on one pin, with nothing between the clevis ears |
| Lift cylinder, base end | Clevis 76.2 mm wide, 25.4 mm gap | The two side panels, 120 mm apart, with the R1 pin | Fits, but with nothing between the ears and about 22 mm of free pin on each side. The pin is loaded in bending, with no spacers |

The bucket pivot has a related problem: U2's 63.5 mm inside width equals the 63.5 mm arm, so there is no side clearance and no room for the thrust washers or bushings that September's M9 asks for. That rubbing, together with the zero-clearance pin holes (September's P6), is the 523–744 mm³ that the collision check budgets as arms/bucket.

**Fix:** pick the catalogue cylinders (September's U3, B6 and B7) and take their end types and dimensions from the catalogue. The usual pattern is a rod eye or cross-tube at the cylinder and a clevis on the machine. Then size the mounts around them with washer and bushing allowances, add `base_end` and `rod_end` parameters to `hydraulic_cylinder()`, and pass the pin diameters in rather than deriving them from the bore. This also settles B7, and it is the step before the cylinders can be ordered. The lug redesign for September's P14 should be done at the same time.

### X3. The bucket cylinders' base ends cut through the bottom of T3 — **High**

T3 lies flat, its 6" face horizontal. U1 hangs 66.7 mm below it, and the base pin is 38.1 mm below T3's underside ([main:3500](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3500)). The cylinder's base clevis block is 91.4 mm square around that pin, so it reaches 7.6 mm above T3's underside, through the 6.35 mm wall. Measured per cylinder:

- base clevis block in T3: 18.7–22.0 cm³, in all 17 poses
- base cap in T3: up to 7.5 cm³, in all 17 poses
- **barrel** in T3: 1.0–5.9 cm³, in 13 of 17 poses (every pose except full dump)

The repo check sees these too, inside its 370 cm³ arms/hydraulics budget (S1).

**Fix:** follows from X2. A cylinder with a compact base end (eye or cross-tube) would clear. Otherwise the pin has to move down far enough to clear both the block (7.6 mm plus clearance) and the barrel, which runs close under T3. That means a longer lug (September's P14 asks for a stronger one anyway) and a re-check of the bucket-cylinder geometry and stroke.

### X4. The bucket's plates overlap each other — **Medium**

- **Both side plates are 6.35 mm off.** `bucket_side_plate()` ([main:3580-3613](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3580-L3613)) places the profile with `translate([x_pos, …]) rotate([0, -90, 0]) linear_extrude(PLATE_1_4_INCH)`. That extrudes toward −X, while `x_pos` assumes +X. Both plates land 6.35 mm toward −X from where the back and bottom plates' tabs expect them. The left one sits outboard of its tabs (X −562.7 to −556.4), and the right one sits inside the bucket (X 543.6 to 550.0), where it overlaps the back plate (17.2 cm³), the bottom plate (22.7 cm³) and the cutting edge (9.7 cm³). The slots are cut at `x_pos - 1` ([main:3603](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3603), [:3609](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3609)), so they only reach 1 mm into either plate. The bucket's outside width is also 6.35 mm off-centre. The drawings flag the slot depth on drawing P14.
- **The cutting edge is inside the bottom plate.** The edge is a 1,100 × 19.05 × 80 mm bar placed at `BUCKET_DEPTH - PLATE_3_4_INCH` ([main:3632](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3632)), which is inside the last 19 mm of the bottom plate (133.1 cm³), standing 80 mm up from the floor's underside. That makes it a 74 mm dam across the lip. A loader's cutting edge usually carries the floor forward, flush with it and bevelled. And if the bar were welded to the front of the bottom plate as drawn, P13 (1,112.7 × 600) would be 19 mm too long. This one is new.

**Fix:** translate the side plates by `+PLATE_1_4_INCH` (or extrude with `rotate([0, 90, 0])` and mirror the profile), and cut the slots through the plate. Decide the cutting edge: either shorten the bottom plate by `PLATE_3_4_INCH` and lay the edge flat as its front strip, or place it in front of the floor. Then add a bucket × bucket rule to the collision check (S1).

### X5. The lift-cylinder base pin R1 is too short for its cotter pins — **Medium**

`cylinder_mounting_lug()` ([main:1284-1290](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1284-L1290)) makes the pin `SANDWICH_SPACING + 40` = 160 mm long. The stack it passes through, from the outer face of the outer panel to the inner face of the inner panel, is 145.4 mm, which leaves 7.3 mm at each end. `clevis_pin()` puts the cotter holes `pin_dia / 2` = 12.7 mm in from each end, which is inside both side panels (the cotter pins overlap the panels and the back plate). So R1 as drawn ("PIN 25.4x160", 2 per machine) can't be retained. This is new.

**Fix:** make the length the stack plus two washers, two cotter pins and some clearance (about 180 mm), or use a through-bolt with a lock nut. Then add a check that every pin's retention features fall outside the parts it passes through.

### X6. The bottom angles run through the front motor flanges and into the front corner angles — **Medium**

September's P10 found that A6 always falls back to 200 / 300 / 250 mm segments, because its part file can't see `ANGLE_SEGMENT_*` ([a6:114-147](../../DESIGN-STRUCTURAL/openscad/parts/structural/angle_iron_a6_bottom_horizontal.scad#L114-L147)). The per-part check shows what that does physically, in all ten runs (six on the bottom plate, four on the motor plates):

- Segment 3 runs from Y 1,058.8 to 1,308.8, straight past the front axle. On the motor plates' inboard faces it runs through the front UWU motor flanges: 22.0 cm³ per motor. Its far end goes 10.4 mm into the front stiffener's corner angles: 3.4 cm³ in each of 8 places.
- Segment 1 ends at Y 352.4, 47 mm into the rear motor flanges: 5.5 cm³ per motor.

The intended lengths (146 / 546.8 / 97.6) clear the motor flanges by 6.35 mm. But they don't solve the front end: the intended segment 3 runs from Y 1,251.6 to 1,349.2, which would overlap the corner angles (Y 1,298.4–1,349.2) for their full 50.8 mm. So segment 3 must also end at about Y 1,298 (about 47 mm long), or be dropped.

The front corner angles also start 3.2 mm too low. `front_stiffener_plate()` sets `z_start = FRAME_Z_OFFSET + BOTTOM_PLATE_INNER_TRIM - PLATE_1_4_INCH` with the comment "Start at bottom stiffener plate top" ([main:2109-2111](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L2109-L2111)). That is the plate's *bottom*, and the angles then start `angle_iron_trim` (3.175 mm) above it, so each is 3.2 mm inside the bottom plate: 1.9 cm³ in each of 8 places.

**Fix:** move the segment layout into params (or a `derived.scad`, September C1) so that A6 sees the real lengths, and derive the last segment's end from the front angles' position. Start the front angles at the top of the bottom plate.

### X7. The platform's stowed lock pin goes into solid steel — **Medium**

When `fold_angle ≤ 45`, the lock pin is drawn at `pivot + PLATFORM_ARM_LENGTH × (−sin, cos)` ([main:4338-4358](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L4338-L4358)). Stowed (0°), that is 425 mm straight above the pivot, at Z 755. But the stowed arm ends at Z 680, so the pin is 75 mm beyond the end of the arm it is meant to hold. It passes through the inner side panel (2.5 cm³) and the inner A2 angle (1.2 cm³), neither of which has a hole there. September's P2 found that `side_panel.scad`'s stowed-lock hole is never cut either, so there is no stowed lock in any form. The deployed lock (fold > 45°) does go through a hole in the panel.

The binary switch also draws the deployed pin while the platform is still folding: at 60° it intersects the arm (1.2 cm³). That is only a drawing artefact.

**Fix:** decide where the stowed lock engages the arm (for example a hole near the end of A7), cut matching holes in the inner panel and A2, and draw the pin only at 0° and 90°. The collision check should sweep `platform_fold_angle` (S1).

### X8. Drawing-only placement errors — **Low**

These don't change any part, but they produce large overlap volumes that hide real ones from the collision check (S1):

- **The UWU motors are drawn 3.2 mm into their mounting plates.** `uwu_hydraulic_motor()` ends its flange and its body at Z = 0 ([main:3131-3150](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L3131-L3150)), and the caller puts Z = 0 on the plate's mid-plane. That is 107.3 cm³ of flange per motor, four motors. Shift the motor by half the plate thickness.
- **The arm pivot nuts are misplaced.** `arm_pivot_assembly()` places each nut with `translate([±(pivot_length/2 - nut_h/2), 0, 0]) rotate([0, 90, 0]) hex_nut(…)` ([main:1323-1366](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1323-L1366)), as if `hex_nut()` were centred. It extrudes from 0 to `nut_h` ([main:926-939](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L926-L939)), so both nuts move `nut_h/2` toward +X. One ends up 5 mm inside a side panel (8.2 cm³), the other 25 mm clear of its panel and half off the end of the pin. The 226.4 mm R2 pin itself leaves room for both nuts.

### X9. UTU variant: the drive motor, the inner idler bearings and the chain closure — **High** (UTU only)

- **The drive motor is drawn inside the inner wall panel.** `utu_drive_axis()` places the motor at `side_mult * INNER_WALL_X`, the panel's *outboard* face ([UTU:1240-1244](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L1240-L1244)), and the motor's flange extends 12.7 mm inboard from there. So the flange occupies the panel exactly (454.6 cm³ per side) and the Ø152 body passes through it (231.0 cm³). The drive shaft passes through the outer wall panel (10.0 cm³). Neither panel has a hole. This is September's B10, measured. The comment says the motor mounts to the panel with its body toward the centre, so the flange belongs on the inboard face, `INNER_WALL_X - PANEL_THICKNESS`, and the panels need the motor pilot, motor bolt and shaft holes.
- **The inner idler bearings are drawn inside their plates.** The comment at [UTU:1201-1206](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L1201-L1206) says "Bearing flange seats on plate's outboard face, housing extends inboard". The code puts the whole bearing inboard of that face, so the flange occupies the 1/2" plate itself (203.2 cm³ per bearing, four bearings) and the housing sticks out of the plate's inboard face. Move the bearing out by the flange thickness and cut a 2.5" hole for the housing, or turn it round.
- **The chain has an odd number of links.** `_utu_target_links = ceil(…)` gives 41 ([UTU:353](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L353)), and links alternate inner and outer by `i % 2` ([UTU:1150](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25_UTU.scad#L1150)). So links 0 and 40 are both inner links, and they overlap at the closure (15.7 cm³ per track). A roller chain with an odd number of pitches needs an offset link. Round the count up to an even number and re-snap the idler position, or model an offset link. Separately, the link plates' holes are smaller than the 1" bushings through them (0.64 cm³ at each of 50 joints per track). That is fine for a visualisation, but it can't become a part drawing.

The frame interferences of X1, X5 and X6 appear in the UTU variant too, because it uses the same frame modules.

### X10. Contacts at the ends of the range — informational

- **Curl stop.** With the arms down and the bucket at the defined +50° stop, the arm-tip plates are inside the bucket back plate (4 × 11.1 cm³) and the drop-leg tubes touch it (2 × 1.0 cm³). The plates meet before the defined stop, which `collision_rules.json` already documents.
- **Full dump with the arms down.** With the arms at −27.7° and the bucket dumped past about −85° relative, each bucket cylinder's rod hits the front stiffener plate (5.9 cm³) and a corner angle (2.2 cm³). It is clear at −75°, and at −94.4° with the arms at −20°. On level ground the bucket lip is below ground in those poses, so this only happens when dumping over an edge. A dump stop, or an informational rule, would cover it.

---

## 4. Analysis, CI and tooling

### S1. The collision check passes with real collisions inside its budgets — **High**

The per-pair budgets in [collision_rules.json](../../tools/collision-check/collision_rules.json#L19-L26) were set from the overlap measured over the pose envelope, plus a margin. Its comment says they "encode joint simplifications still in the model". The per-part check shows what is in each budget:

| Pair | Measured | Budget | What the overlap is |
|---|---|---|---|
| frame/wheels | 511.4 cm³ | 590 cm³ | UWU motors 3.2 mm into their plates (429 cm³, X8), A6 segments through the motor flanges (55 cm³, X6), shafts through the blind bearing holes (27 cm³, S6) |
| frame/hydraulics | 198.7–216.4 cm³ | 250 cm³ | The lift cylinders' base ends in the back plate and A1/A2 (about 85 cm³, X1). Most of the rest is the duplicate base pins and their nuts (C7) |
| arms/hydraulics | 278.8–313.6 cm³ | 370 cm³ | The bucket cylinders' clevises around the U1 lugs (127 cm³, X2), in T3 (X3), the lift rod clevises in the arm plates (59 cm³, X2), and duplicate pins (C7) |
| bucket/hydraulics | 57.3 cm³ | 66 cm³ | Duplicate rod pins (55 cm³, C7) and the rod clevis grazing U3 (X2) |
| arms/bucket | 523–744 mm³ | 860 mm³ | Zero side clearance at the bucket pivot (X2, September's P6) |

So a new interference of up to 79 cm³ between the frame and the wheels, or up to 56 cm³ between the arms and the hydraulics, would pass today. The check also can't see:

- an interference inside one group: frame × frame (X1's plate through the panels, X6), bucket × bucket (X4), arms × arms
- the platform's fold range: it renders the platform once, at the default fold (X7)
- anything in the UTU variant (X9)

**Fix:** label parts instead of groups. The tool already exports per-group STLs; exporting the CSG tree and splitting it into named parts, as this review did, takes about a second per pose before rendering, and unique parts can be cached across poses. Then give each *intended* contact (a pin in its hole, a weld) its own small budget, leave every other pair of parts at the default, and add the platform fold angle and the UTU variant to the sweep. The budgets can then shrink as the joints get real clearances. The scratch scripts used for this review can be contributed as a starting point.

### S2. The stability check uses masses that disagree with the model — **Medium**

The analysis takes hand-entered masses ([structural_analysis.scad:186-191](../../DESIGN-STRUCTURAL/openscad/analysis/structural_analysis.scad#L186-L191)): frame 350 kg, arms 180 kg (with cylinders), bucket 120 kg, nothing for the platform. The drawing pipeline computes the steel mass of every part from the same geometry ([bom.csv](../../DESIGN-STRUCTURAL/drawings/generated/bom.csv)). Grouped by assembly:

| Group | Analysis assumes | Steel in the drawings | Parts counted |
|---|---|---|---|
| Frame | 350 kg | **571 kg** | Side panels (317 kg), stiffener and motor plates, angles A1–A10, T1, T2, R1, R2 |
| Arms | 180 kg with cylinders | 128 kg without cylinders | Arm plates, pivot plates, T3, T4, DOM, A5, U1 |
| Bucket | 120 kg | **92 kg** | P12, P13, P14, P19, U2, U3, R4 |
| Platform | not counted | 29 kg | P15, P16, A7, A8, pins |

Re-running the analysis with `-D AN_MASS_FRAME=571 -D AN_MASS_BUCKET=92` moves the lowest tipping load from 184 kg to 302 kg, and the rated operating capacity from **92 kg to 151 kg**. The frame alone accounts for most of it (137 kg with only the frame mass changed). The conclusion doesn't change: the machine is light and its wheelbase short for its reach, and it needs counterweight or a longer wheelbase. But the published figure should come from the geometry, not from a frame estimate that is 221 kg light.

**Fix:** have `generate_part_drawings.py` write the group masses (and CoG) to a small `.scad` file that the analysis includes, or have the analysis compute volumes itself. Add the platform, and the cylinders' catalogue masses once they are chosen.

### S3. The model's own self-checks still don't fail anything — **Medium**

September's B1c. `SAFE? NO` (bucket-cylinder parallelism), `WARNING: Wheels will NOT touch ground` and the lift cylinder's −1.0 mm clamp are still plain `echo()` lines. The structural-analysis workflow gates only on its own `STRUCT_KNOWN_ISSUES` list, which is a good pattern. Extending the same known-issues gate to the solver's checks would stop new failures from slipping in, without having to fix the old ones first.

### S4. `structural_analysis.scad` prints 81,721 warnings when opened on its own — **Low**

It is include-only: the main file includes it at its end, after every parameter it reads. Opened on its own, every parameter is undefined. Add a guard at the top, for example `assert(!is_undef(ARM_MAIN_LEN), "Open lifetrac_v25.scad: it includes this file")`.

### S5. `generate-jig-previews.yml` still fails on every push — **Low**

The latest run on `main` (2026-10-18) failed at "Commit and push renders", for the reason September found: it adds `renders/*.png`, which the root `.gitignore` ignores. Either upload the renders as an artifact, as `generate-part-svgs.yml` now does, or un-ignore that folder. Until then the workflow is red on every push that touches the jigs.

### S6. The drawings flag seven model issues, and two CNC routes disagree — **Medium**

The drawing pipeline is a big step forward. It renders every part from the assembly's own modules, counts parts from `BOM_PART` markers, and prints known model issues on the drawings. Those issues are all still in the model:

| Drawing | Issue printed on it | Confirmed here |
|---|---|---|
| P1, P2, P3 | UWU bearing holes modelled blind, 8.35 mm deep in the 12.7 mm panels (`uwu_bearing_holes_3d()` uses `center=true`, [main:1016-1017](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L1016-L1017)) | Each UWU shaft passes through 4.3 mm of uncut panel, at all 8 crossings (3.4 cm³ each) |
| P4 | Plate passes through both inner side panels | X1, which also finds the cylinder conflict |
| P7, A6-1, A6-2, A6-3 | A6 segments 200 / 300 / 250 against plate holes for 146 / 546.8 / 97.6 | X6 |
| P8 | The four UWU motor bolt holes are rotated off the plate (`uwu_motor_mount_holes()`, [main:2475-2495](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L2475-L2495)) | Confirmed by reading the code: `rotate([0, 0, angle])` turns the bolt pattern about Z, so the holes move off the plate in X, although the comment says "Rotate in YZ plane". It should be `rotate([angle, 0, 0])` |
| P14 | Bucket side plate offset 6.35 mm; tab slots only 1 mm deep | X4 |
| A4 | Six placements use `mirror([1, 1, 0])`, which swaps the hole patterns of the two legs | Not measured |
| U1, U2, U3 | `u_channel_lug()` cuts the lug to the tube size (76.2) instead of its length (80 / 100), so U2 and U3 lose their four base bolt holes ([main:790-857](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L790-L857)) | The drawn lugs are 76.2 × 76.2 × 66.7 in `bom.csv` |

Each fix is a few lines, and together they are the cheapest way to make the drawing set trustworthy.

There are now two routes from the model to a cutting file, and they disagree. The drawings' DXFs come from the assembly modules and carry every hole. `cnclayout.scad`, `export_for_cnc.scad` and the `parts/export_*.scad` wrappers come from `parts/side_panel.scad` and the other part files, which lack those holes (September's P2) and include parts the assembly doesn't use (September's P7); the layout has its own problems too (September's N1–N4). Either retire the old route, or point it at the same modules, and say in the README which files a fabricator should use.

---

## 5. Clean-up and improvement opportunities (new since September)

September's C1–C6 still apply; C1 (one source of truth) would prevent most of X5, X6 and S2. New items:

- **C7. Remove the duplicate cylinder pins.** `oriented_cylinder()` draws its own pins and nuts, sized from the rod (`clevis_pin_dia = rod * 0.6`, `rod_pin_dia = clevis_pin_dia * 0.8`, [main:719-772](../../DESIGN-STRUCTURAL/openscad/lifetrac_v25.scad#L719-L772)), on top of the pins that the lugs and mounts draw. Add a `draw_pins = false` option and let the mount own the pin. That removes the 46.4 / 29.9 / 27.3 cm³ duplicates that inflate the collision budgets, and the `NUT 22.86` / `NUT 18.288` markers that the drawings have to ignore (`ignore_markers` in [parts_manifest.yaml](../../DESIGN-STRUCTURAL/drawings/parts_manifest.yaml)).
- **C8. Make `hex_nut()` centred, or document that it isn't.** X8's nut error comes from callers assuming it is centred. Merge it with `fasteners.scad`'s version at the same time (B12).
- **C9. Cut the UWU bearing holes through.** In `uwu_bearing_holes_3d()`, extrude `panel_thickness + 4` from −2 instead of `center=true` on a face-origin panel. This clears drawings P1–P3 and 27 cm³ of the frame/wheels budget.
- **C10. Separate debug output from data.** The main file prints 563 echo lines, and tools read 241 of them: the 180 `BOM_PART` markers that the drawings depend on, the four `COLLISION_ENVELOPE` / `COLLISION_POSE` / `COLLISION_CYL` lines that [`collision_check.py`](../../tools/collision-check/collision_check.py#L64) parses, and the 57-line structural-analysis block (`STRUCTURAL ANALYSIS DETAIL` to `OVERALL:`) that [`openscad-structural-analysis.yml`](../../../.github/workflows/openscad-structural-analysis.yml#L83-L95) extracts (the job fails without its `STRUCTURAL ANALYSIS SUMMARY` line). Those must stay on. The other 322 are debug prints and the model's self-checks: keep the self-checks visible, or make them asserts (S3), and put the debug prints behind a `VERBOSE` flag, so a change in the data lines stands out in a diff. The other hygiene counts September gave are about the same today: 567 `echo(` call sites, 140 `color(` calls and 134 `is_undef(` uses across the 59 files.
- **C11. Delete or fix the test files.** `test_cylinder_sizing.scad` (49 warnings) and `test_params_v3.scad` (1 warning) test variables that no longer exist. The stray files from September's section 5.6 are all still present.
- **C12. Assert the interfaces the interference check found.** Cheap `assert`s would have caught X4, X5 and X6 at compile time: side plates outside the tabs, pin length ≥ stack + retention, A6 segment ends ≤ the front angle's Y, and so on. They also document the design intent next to the code.

---

## 6. Recommended order of work

1. **Choose the hydraulic cylinders and their end types** (X2, with September's U3, B6, B7). Every joint, lug and pin depends on this, and the lug redesign for September's P14 should use the result.
2. **Decide how the back of the frame is closed** (X1), then redraw the back stiffener and its angles.
3. **Make the one-line geometry fixes** that the drawings already flag or that this review found: the bucket side-plate offset and the cutting edge (X4), blind bearing holes (C9), the motor bolt holes (drawing P8), the lug length (drawings U1–U3), the A6 segment lengths and the front end of segment 3 (X6), the front angles' start height (X6), the motor and nut placement (X8), R1's length (X5) and the stowed lock (X7). Each one clears a CHECK BEFORE MAKING note or a collision budget.
4. **Tighten the collision check** to per-part rules, add the platform fold and the UTU variant, and lower each budget as its joint is fixed (S1).
5. **Take the analysis masses from the geometry** and re-run the stability check (S2).
6. **Fix the UTU variant** (X9, with September's B9–B11).
7. Then continue with September's order of work: one source of truth (C1), asserts for the self-checks (S3), and retiring the old CNC route (S6).

---

## Appendix A: Per-part interference results

Overlaps from the per-part check, excluding the intended overlaps described in section 0. "Poses" counts the 17 arm and bucket poses unless noted. Volumes are per instance; "×n" gives the number of instances.

### A.1 Main assembly

| Parts | Volume | Poses | Finding |
|---|---|---|---|
| Bucket cutting edge × bucket bottom plate | 133.1 cm³ | 17/17 | X4 |
| UWU motor flange × motor mounting plate, ×4 | 107.3 cm³ | 17/17 | X8 |
| Bucket-cylinder base clevis × U1 lug, ×2 | 63.5–63.9 cm³ | 17/17 | X2 |
| Back stiffener plate × inner side panel, ×2 | 52.4 cm³ | 17/17 | X1 |
| UWU motor body × motor mounting plate, ×4 | 51.4 cm³ | 17/17 | X8 |
| Lift-cylinder pin (from `oriented_cylinder`) × R1 pin, ×2 | 46.4 cm³ | 17/17 | C7 |
| Bucket-cylinder base pin × U1 lug pin, ×2 | 29.9 cm³ | 17/17 | C7 |
| Bucket-cylinder rod pin × U3 lug pin, ×2 | 27.3 cm³ | 17/17 | C7 |
| Bucket bottom plate × right side plate | 22.7 cm³ | 17/17 | X4 |
| Motor-plate A6 segment 3 × front UWU motor flange, ×2 | 22.0 cm³ | 17/17 | X6 |
| Bucket-cylinder base clevis × T3, ×2 | 18.7–22.0 cm³ | 17/17 | X3 |
| Lift-cylinder base clevis × back stiffener plate, ×2 | 19.8–21.0 cm³ | 17/17 | X1 |
| Bucket back plate × right side plate | 17.2 cm³ | 17/17 | X4 |
| Lift-cylinder rod clevis × arm side plate, ×4 | 14.7 cm³ | 17/17 | X2 |
| Lift-cylinder base clevis × A1, ×2 | 11.1–12.6 cm³ | 17/17 | X1 |
| Lift-cylinder base clevis × A2, ×2 | 10.7–12.1 cm³ | 17/17 | X1 |
| Arm-tip side plate × bucket back plate, ×4 | 11.1 cm³ | curl stop only | X10 |
| Cutting edge × right side plate | 9.7 cm³ | 17/17 | X4 |
| Arm pivot nut × side panel, ×2 | 8.2 cm³ | 17/17 | X8 |
| Bucket-cylinder base cap × T3, ×2 | up to 7.5 cm³ | 17/17 | X3 |
| Bucket-cylinder barrel × T3, ×2 | 1.0–5.9 cm³ | 13/17 | X3 |
| Bucket-cylinder rod × front stiffener plate, ×2 | 5.9 cm³ | arms down, full dump | X10 |
| Bucket-cylinder rod × front corner angle, ×2 | 2.2 cm³ | arms down, full dump | X10 |
| Motor-plate A6 segment 1 × rear UWU motor flange, ×2 | 5.5 cm³ | 17/17 | X6 |
| Lift-cylinder pin nuts × A1/A2 and side panels | 1.3–4.5 cm³ | 17/17 | C7 |
| UWU shaft × side panel (blind bearing hole), ×8 | 3.4 cm³ | 17/17 | S6, C9 |
| A6 segment 3 × front corner angle, ×8 | 3.4 cm³ | 17/17 | X6 |
| Stowed lock pin × inner side panel, ×2 | 2.5 cm³ | platform at 0° | X7 |
| Front corner angle × bottom stiffener plate, ×8 | 1.9 cm³ | 17/17 | X6 |
| Stowed lock pin × A2, ×2 | 1.2 cm³ | platform at 0° | X7 |
| Lock pin × platform arm, ×2 | 1.2 cm³ | platform at 60° | X7 |
| Bucket-cylinder rod clevis × U3 lug wall, ×2 | 0.9 cm³ | 17/17 | X2 |
| R1 cotter pins × side panels, ×4 | 0.19 cm³ | 17/17 | X5 |
| U2 lug and pin × arm-tip plates | 0.06–0.13 cm³ each | 17/17 | X2; September's P6 |

### A.2 UTU variant (default pose), per side

| Parts | Volume | Finding |
|---|---|---|
| Drive motor flange × inner wall panel | 454.6 cm³ | X9 |
| Drive motor body × inner wall panel | 231.0 cm³ | X9 |
| Inner idler bearing × inner bearing plate, ×2 | 203.2 cm³ | X9 |
| Track links 0 and 40 (both inner) | 15.7 cm³ | X9 |
| Drive shaft × outer wall panel | 10.0 cm³ | X9 (B10) |
| Link plate × bushing, ×50 | 0.64 cm³ | X9 |
| Frame interferences shared with the main model | as A.1 | X1, X5, X6 |

---

## Appendix B: Reproducing the checks

All commands run from `LifeTrac-v25/DESIGN-STRUCTURAL/openscad` with OpenSCAD 2021.01.

```sh
# Evaluate a file and count OpenSCAD's warnings (2021.01 writes them into the echo file;
# the model's own warnings are ECHO lines, so count only lines that start with WARNING:)
openscad -o out.echo lifetrac_v25.scad && grep -c '^WARNING:' out.echo

# Export the evaluated CSG tree of one pose; this is the input to the per-part split
openscad -o pose.csg -D ARM_LIFT_ANGLE=0 -D BUCKET_TILT_ANGLE=0 lifetrac_v25.scad

# Platform poses
openscad -o pose.csg -D ARM_LIFT_ANGLE=-27.7092 -D platform_fold_angle=0 lifetrac_v25.scad

# Stability with geometry-derived masses (S2)
openscad -o mass.echo -D AN_MASS_FRAME=571 -D AN_MASS_BUCKET=92 lifetrac_v25.scad
grep -o "Rated operating capacity: [0-9]* kg" mass.echo
```

The per-part split walks the `.csg` tree from the top, accumulating `multmatrix` transforms through `group`, `multmatrix` and `color` nodes, and treats the first node of any other kind (`difference`, `union`, `cylinder`, `linear_extrude` and so on) as one part. Each distinct part subtree is rendered once to a mesh in its own frame, then placed with its transform. Pairs whose bounding boxes overlap are intersected exactly, and any intersection above 1 mm³ is recorded.
