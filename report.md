# Hall-sensor glove finger part: report

**Revision 7. All four fingers are built, plus a one-piece hand with an electronics box.**

Changes in revision 6:
- **Splay ±15° on every finger** (30° total), down from ±16° on index, middle and ring and ±30° on the little finger. Normal active MCP abduction is about 20–30° (goniometry norms: [Physiotutors](https://www.physiotutors.com/wiki/wrist-hand-active-range-of-motion/), [Physiopedia](https://www.physio-pedia.com/Goniometry:_Finger_Metacarpophalangeal_Joint_Abduction)).
- **Little finger now uses the same 11° + 11° corner cuts** as the others. This removes its pocket windows, and its flexure no longer needs trimming. Its splay clearance at ±15° is 0.48 mm.
- **The fingers fan out in the hand layout** (section 6).
- **The finger-to-box strips taper** from the A width to 6 mm at the box.
- **Revision 7:** the fan now comes from your rest-pose photo, a 1.6° step between neighbouring fingers (section 6). The box is 60 mm wide.

Commands:
- `python finger_part.py hand`: all fingers, clearance checks, and the hand (about 1 min).
- `python finger_part.py all`: the four fingers only.
- `python finger_part.py`: the index finger only.

Changes in revision 5:
- **All fingers updated:** middle, ring and little now have every index-finger change from revisions 2 to 4.
- **Little-finger flexure (rev 5 only):** its old 20°/21° splay cuts started inside the rounded flexure notch, so the flexure was trimmed to follow the holder faces. This is no longer needed with the 11° cuts in revision 6.
- **A now tapers into a strip:** at its back end A curves down into a flat 0.8 mm strip, the same way B blends into the bridge. A stand-alone finger part therefore ends part way down that slope, at about 1.6 mm high.
- **One-piece hand:** `out/step/hand.step`, `out/stl/hand.stl` and `out/preview/hand.png`. It is one solid; see section 6.

Requires `pip install cadquery matplotlib`. The script writes `out/step`, `out/stl`, `out/preview` and `out/clearance_<fingers>.json`. The preview folder has, per part: a PNG with top, side, bottom and iso views; top, side and bottom SVG line drawings; and `finger_index_sections.png`, cross-sections through every pocket.

Changes in revision 4:
- **Rounded flexure notches:** in plan view, the gaps beside f1 and f2 now end in a half-circle of radius 0.75 (half the 1.5 mm gap), tangent to both holder faces. This removes the sharp inside corners at the flexure roots.
- **Flexure width:** still 3.0 mm at its centre line, where it bends. It widens smoothly to 4.5 mm where it meets the holders, so expect it to be a little stiffer, mostly sideways (splay).
- **Hinge clearances:** unchanged; the check uses the holders only.
- **New preview:** `out/preview/finger_index_flexures.png`, a plan section through the flexure layer.

Changes in revision 3 (less blocky):
- **Height taper:** each holder stays full height (4.85) only over its pockets plus 0.85 mm. Beyond that the top follows a smooth S-curve, flat at both ends, down to:
  - the bridge thickness (0.8), with the curve continuing 3 mm onto the strip so B and C blend into the bridge;
  - Z = 2.4 at A's back end;
  - Z = 1.6 at D's tip.
- **Rounded edges:** the top long edges are rounded, R1.5 on A and B and R0.8 on C and D. A's back corners and D's tip corners are rounded R2 in plan view.
- **Narrower C and D:** reduced from 8.5 to **6.0 mm** (the 4.3 mm sensor pocket plus two 0.85 mm walls). The bridge now tapers from 9.65 to 6.0.
- **Wire grooves:** A's and C's grooves now run out onto the sloped tops, so the C wires come down the slope onto the bridge.
- **Velcro conflict:** C and D are now narrower than the 8 × 8 mm velcro pad. Use pads about 6 × 8 mm, or let them overhang.
- **Volume:** down from 1.44 to 1.19 cm³.
- **Clearances:** unchanged.

Changes in revision 2:
- The magnet pockets now have a round ceiling.
- The bridge is a flat strip, as wide as the holder at each end.
- The pre-bends, gussets and cable guides on the bridge are removed.
- The 0.75 mm wall is left as it is for now.

Files:
- `finger_part.py`: all parameters at the top, plus `make_finger(finger="index", **overrides)`, `make_coupon()` and `check_clearances()`
- `out/step/finger_index.step` (+ `.stl`)
- `out/step/fit_test_coupon.step` (+ `.stl`): one sensor pocket with lead slot and groove, the f1 joint, one magnet pocket with an "N" mark. It uses the same heights as the real part. To try other fits, call `make_coupon(clr_magnet=…, clr_sensor=…)`.

Each part is one valid solid. Volume is about 1.44 cm³.

## 1. Hinge clearance (section 6)

The moving holder is rotated rigidly about its flexure centre line. Steps are 2° for flex and splay, 1° for hyperextension, and the end angles are always included. The flexures are left out because they deform; the check is holder against holder only. The moving body is B for f1 and D for f2. The bridge, C and D stay more than 8 mm away from A.

All four fingers were re-checked in revision 5.

| Case | index | middle | ring | little | worst at | at rest (0°) |
|---|---|---|---|---|---|---|
| f1 flex 0→100° | 0.351 | 0.351 | 0.351 | 0.351 | 100° | 1.50 |
| f1 hyperext. 0→15° | 0.428 | 0.428 | 0.428 | 0.428 | 15° | 1.50 |
| f1 splay ±15° | 0.411 | 0.411 | 0.411 | 0.480 | at full splay | 1.50 |
| f2 flex 0→100° | 0.351 | 0.351 | 0.351 | 0.351 | 100° | 1.50 |
| f2 hyperext. 0→15° | 0.428 | 0.428 | 0.428 | 0.428 | 15° | 1.50 |

Values are minimum clearances in mm. The maximum in every case is 1.50 mm, the open hinge gap at 0°. All cases stay at or above the 0.3 mm limit.

- **Flex:** the two bottom corners at the hinge are both 0.85 mm from the hinge axis. At 100° they come within 0.35 mm, so there is only about 3° of margin beyond 100°.
- **Hyperextension:** this needed a 0.4 mm 45° chamfer on the top edges that face each hinge gap.
- **Splay:** this needed radial cuts on the outer corners of A and B, as seen from the f1 centre. They are 11° + 11° on every finger (revision 6).

## 2. Assumptions (not specified, so I chose)

1. **Origin Z:** X = Y = 0 is at the f1 centre, but **Z = 0 is the bottom face**, not the f1 mid-plane (mid-plane is at Z = 0.4). The spec says both; using the bottom face means all four parts share the bed plane and can be merged with a pure X/Y shift.
2. **Pocket ceilings** follow the spec: nominal top + clearance, so the sensor ceiling is at 4.05 and the magnet ceiling at 4.00. A part pushed up to its ceiling sits 0.15 mm (sensor) or 0.10 mm (magnet) above nominal. That puts the element centre at Z 2.55 and the magnet centre at 2.50 instead of 2.4: a 0.05 mm mismatch between the two. If the clearance is used up by the TPU squeezing the part, there is no offset.
3. **The magnet pocket is a vertical slot (3.2 X × 2.2 Y) with a half-round ceiling** (radius 1.6, axis along Y) centred on the magnet centre, Z = 2.4. The ceiling follows the disc and prints as an arch, so only the short top of it needs bridging.
4. **The leads come out of the top of the body** (the sensor is a through-hole part mounted upside down). They pass through the 3.8 × 0.8 slot in the pocket ceiling. The lead row is assumed centred in the 1.5 mm body thickness, so the slot is centred on the pocket. Change this with `LEAD_Y_OFFSET`. `HALL_ELEMENT_OFFSET` moves the pocket so the element stays at a = 2.5.
5. **Holder widths** are set by pockets plus 0.85 mm (two-line) outer walls: A = 10.75, B = 9.65 (≤ 13). C and D are 6.0 (rev 3; narrower than the 8 mm velcro pad).
6. **Holder lengths:** A runs to Y = −11.0 (limit 14). D ends 9.0 past f2 (limit 11).
7. **Wire grooves on A:** the two 4.5 mm grooves would overlap by 0.25 mm, so they are merged into one 9.25 mm groove with 0.75 mm side walls. Each groove starts 0.45 mm behind the back wall of the sensor pocket. A 1.0 mm deep groove over the pocket would break through the 0.8 mm roof. The leads bend over a strip about 1 mm wide before dropping into the groove.
8. **No groove on B.** Its roof over the magnets is only 0.85 mm. The middle sensor's wires pass over B's flat top and loop through the open space above f1.
9. **Polarity letters are engraved 0.3 mm into the bottom, not raised**, so the bottom stays flat. They are mirrored so they read correctly when you look at the bottom: N at the −X magnet, S at the +X magnet, N on D.
10. **Clearance model:** rigid rotation about the flexure centre line, flexures excluded, as the spec allows.

## 3. Changes and conflicts with the spec, with reasons

| Item | Spec | Model | Reason |
|---|---|---|---|
| B and C length | about 7 mm | 8.0 mm | The spec also requires an 8 × 8 velcro pad on each holder. |
| Wall between B magnet pocket and f1 gap | 0.8–0.9 (load-bearing) | **0.75 mm** | Fixed by b = 2.6, flex_len = 1.5 and the magnet length plus clearance (2.2). It falls between one and two lines; a variable-width slicer such as Arachne prints it as two thinner lines. Options: accept it, reduce the Y clearance of the magnet, or open it as a window. **Left as is for now (revision 2).** |
| Pocket chamfer | "small" | 0.2 mm (one layer) | This takes the first layer off the 0.45 mm shared wall between A's sensor pockets, so that wall starts 0.2 mm up. It prints as a tiny 45° overhang. |
| Bridge shape | thin strip, about 4 mm wide, with arches | flat 0.8 mm strip on the bed (Z 0–0.8), tapering from 9.65 mm wide (B end) to 6.0 mm (C end), with no pre-bends or cable guides; B and C blend into it over 3 mm | Your request (revisions 2 and 3). |

## 4. Bridge (index)

- **Shape:** flat strip 0.8 mm thick, from Y = 8.78 (B front) to Y = 42.25 (C back), so the free length is 33.5 mm. It tapers linearly from 9.65 mm (B width) to 6.0 mm (C width), and its sides are flush with B and C. The holder tops curve down into it, so the first and last 3 mm of the strip are thicker (a smooth fillet). The free length that can bow is therefore about 27.5 mm.
- **Arch height:** to shorten by 12.5 mm (51.0 → 38.5) it bows up about 11 mm as one arch, or about 5.5 mm if it folds into two arches (over the 27.5 mm free length). Both are estimates from a clamped "1 − cos" arch shape. There is no pre-bend now, so the strip will choose for itself; one arch is most likely.
- **Stiffness:** at 9.65 → 6.0 mm wide (about 7.8 mm on average) the strip is roughly 2× stiffer in bending than the 4 mm strip in revision 1. It will push back harder when shortened. If that is too much, thin it to 0.6 mm (3 layers) or reduce the width in the middle.
- **Wire routing:** with no cable guides, the middle sensor's wires lie loose along the strip.

## 5. Wall and print checks (index)

| Item | Value |
|---|---|
| A sensor pocket → f1 gap | 0.85 |
| B magnet pocket → f1 gap | 0.75 (see section 3) |
| Shared wall between A's sensor pockets | 0.45 |
| Outer side walls of A and B | 0.85 |
| C and D side walls | 0.85 |
| Pocket corners → splay cut | A 0.71, B 0.71 |
| Roof over pockets | 0.80 |
| Flexures | 1.5 × 3.0 × 0.8 (4 layers) |

- Total height is 4.85 mm over the pockets. After rounding the top edges, the thinnest roof over a pocket corner is about 0.55 mm on A and 0.75 mm on C.
- The longest bridged span is 4.3 mm (sensor pocket ceiling). The magnet ceilings are arches. Pockets open downward, so nothing needs supports.

## 6. One-piece hand layout (revision 7)

The origin is the middle-finger f1 centre and Z = 0 is the print bed. This is a **right hand** seen from the back (X + toward the little finger); mirror X for a left hand.

**Knuckle positions (median hand: mean of the 50th-percentile man and woman).**
- **Hand breadth across the knuckles:** 81.5 mm, from men 87 mm and women 76 mm. These are Pheasant's *Bodyspace* tables **from memory, not checked against the source**.
- **Spacing and step-back:** the knuckle spacing and how far each knuckle sits back are **my estimates** (`HAND_MCP`).

**Fan (rest pose), revision 7.** Measured on your photo of a relaxed hand (`out/preview/rest_pose_measurement.png`).
- **Finger angles:** measured from the photo vertical, toward the thumb: index 5.3°, middle 1.2°, ring 0.8°, little 0.6°.
- **Average step:** the angles between neighbours are 4.1°, 0.4° and 0.2°, which average to **1.6°**. That is used as an even step (`REST_STEP`).
- **Accuracy:** the centrelines were drawn by hand on one photo taken at a slight angle, so expect about ±1°.
- **Earlier version:** the Erdogan & Bakirci maximum-spread figures used in revision 6 are dropped.

| Finger | f1 X | f1 Y | fan (+ = toward little) | strip length |
|---|---|---|---|---|
| index | −19.5 | −4.0 | −1.6° | 19.6 |
| middle | 0.0 | 0.0 | 0° | 23.5 |
| ring | 18.0 | −4.0 | +1.6° | 19.6 |
| little | 34.5 | −13.0 | +3.2° | 10.7 |

**Clearances and strips.**
- **Smallest gap between neighbouring parts:** index–middle 8.6 mm, middle–ring 7.1 mm, ring–little 5.9 mm.
- **Strips:** each strip is 0.8 mm thick. It is as wide as A at A's end and tapers to 6 mm at the box (`CONN_W`).
- **Finger length:** the finger parts are still built at the large-hand length; the bridge shortens them for smaller hands.

**Electronics box (mock-up):** a solid cuboid, 60.0 × 40 × 12 mm. Its front face is 10 mm behind the rearmost A (the little finger's), at Y = −34.0, and it runs back to Y = −74.0.
- **Size check:** I have not checked the size against real parts. The contents are a microcontroller, a 16-channel mux (12 sensors) and a LiPo cell. The width is set automatically from where the strips meet the box; length and height are parameters.

## 7. Thumb: mock-up and CMC sensing estimate (revision 8)

Files:
- `thumb_mockup.py` builds `out/step|stl/hand_with_thumb.*` and `thumb_mockup.*`; previews are in `out/preview/`.
- `thumb_cmc_sim.py` writes `out/thumb_cmc_sim.json` and `.txt`.

**Mock-up (your idea, deliberately rough).** The four thumb sensors sit like this:

| Joint | Measures | Sensors | Magnets |
|---|---|---|---|
| CMC (base) | 2 directions | 2, on a holder TS fixed to the hand | 2, on the metacarpal holder T1 |
| MCP | flexion | 1, on T1 | 1, on T2 |
| IP | flexion | 1, on T3 | 1, on T4 |

- **CMC:** T1 runs along the first metacarpal, from 10 mm past the CMC to the MCP. Its two magnets sit 14 and 26 mm from the CMC centre, axis across the web space. They face two sensors on TS, 7 mm away centre to centre. TS is fixed to the hand and joined to the box by a strip.
- **MCP and IP:** these reuse the middle-joint geometry of the fingers (a = 2.5, b = 2.6, h = 2.0, round flexure notches). The flexion range checked for the fingers, 100°, covers the thumb MCP (about 55°) and IP (about 80°).
- **Anchoring:** T1's base end is tied to the box by a narrow strip, close to the CMC where it moves least.
- **Thumb size and placement (estimates from memory):** metacarpal 46 mm; proximal phalanx built at 34 mm. CMC at hand (−24, −62), thumb axis 40° from the fingers.

**How well the two-magnet idea would work: point-dipole simulation.**
- **Ranges:** both CMC rotations are swept, radial abduction −10…+30° and palmar abduction −10…+35°, rotating about the CMC centre.
- **Magnet model:** Ø3 × 2 mm, Br 1.3 T, 10 mm above the rotation axis.
- **Noise:** 1 G for an OH49E with a 12-bit ADC, 0.3 G for a 3-axis I2C Hall sensor (e.g. TMAG5273).
- **Disturbances:** Earth's field (0.5 G, worst direction), and the holder slipping on the soft tissue (1.5 mm along the bone, 1 mm across, 5° roll).
- **"Usable"** means noise and Earth-field error are both ≤ 2° at that pose.

| Layout | Usable part of range | Noise, median (θ / φ) | Earth error, median | Max field | Slip error, median |
|---|---|---|---|---|---|
| A: 2 magnets + 2 single-axis sensors straight across (your idea, mock-up) | 32 % | 2.0° / 3.4° | 1.0° | 1660 G: **saturates** the OH49E when the thumb closes | 4–7° |
| B: as A, sensors offset ±2.5 mm up and down | 41 % | 2.1° / 2.3° | 1.1° | 2100 G: saturates | 4° |
| C: 1 magnet + 1 three-axis sensor | **72 %** | **0.4° / 0.5°** | 0.9° (worst 8.6°) | 630 G: OK | **2–3.4°** |

**Conclusions.**
1. **Your idea works near the rest pose but not over the whole range.**
   - **Weak signal:** two single-axis sensors measure mostly the gap. Out-of-plane movement (palmar abduction) barely changes it near the rest pose, so that direction is weakly sensed.
   - **Lost signal:** when the thumb abducts, the gap opens from 7 mm to about 20 mm, the field drops to a few gauss, and Earth's field takes over.
   - **Saturation:** when the thumb closes in, the field exceeds the OH49E's linear range.
2. **Slip on the soft tissue is the biggest error in every layout.** 1.5 mm of holder movement gives 2–7° of error, more than sensor noise. Mechanical anchoring and calibration on each user matter more than the sensor choice.

**Other ideas (recommendation first).**
1. **One magnet + one 3-axis Hall sensor** (e.g. TMAG5273 or MLX90393, I2C) in TS. Three field components let it solve both CMC angles over most of the range, and it doesn't saturate. Add a second 3-axis sensor in the box, away from the magnets, as an Earth-field reference to subtract. It needs a small PCB and an I2C line next to the analog mux.
2. **Reduce slip:**
   - Keep T1 long (the whole metacarpal).
   - Put it on the dorsal-radial side, where the bone is just under the skin.
   - Strap it around the metacarpal, and keep the tie to the box close to the CMC.
   - Calibrate a few poses for each user.
3. **Two IMUs** (one on T1, one in the box) measuring their relative orientation. There are no distance or saturation limits, but a gyroscope drifts about the vertical axis without a magnetometer, and the glove's magnets disturb a magnetometer. Typically 2–5°, and slip still applies.
4. **Layout B** if you want to stay with analog sensors. It needs a bigger gap (about 9–10 mm) to avoid saturation, and gives about 41 % usable range.

**Limits of this estimate.**
- **Magnet model:** a point dipole is roughly ±20 % accurate closer than 5 mm.
- **Assumed values:** the CMC geometry, ranges, holder offset and noise figures are assumptions, not measurements.
- **Relative use:** use the numbers to compare layouts, not as final accuracy.

## 8. Thumb CMC with simple 1-axis sensors only (revision 9)

Scripts:
- `thumb_cmc_explore.py`: the layouts.
- `thumb_cmc_tradeoff.py`: the table below, written to `out/thumb_cmc_tradeoff.json`.

The model and assumptions are the same as in section 7. Changes for this comparison:
- **Analog only:** every sensor is an OH49E (1 G noise, ±1000 G linear range).
- **Collision limit:** the magnet–sensor gap must be at least 4 mm + r·sin 10°, where r is the magnet's distance from the CMC centre. Otherwise the holders collide when the thumb closes in by 10°.
- **"Usable":** noise and Earth-field error both ≤ 2° and no sensor saturated.
- **"Slip":** the worst angle error caused by the holder sliding 1.5 mm along the bone, 1 mm across it, or rolling 5°. The table gives the median over the range.

A TO-92S sensor can be printed three ways in the flat part: branded face toward X or Y (standing, as in the fingers), or lying flat facing Z.

| Layout | Sensors / magnets | r = 8 mm | r = 14 mm | r = 20 mm |
|---|---|---|---|---|
| A: 2 magnets, 2 sensors straight across (your idea) | 2 / 2 | 49 %, slip 13° (saturates) | 34 %, 9° | 26 %, 7° |
| **D: 1 magnet; one sensor reads X, one lies flat and reads Z** | **2 / 1** | **67 %, 7.5°** | **54 %, 4.8°** | 42 %, 3.6° |
| D2: 1 magnet, 2 X-sensors either side along the bone | 2 / 1 | 72 %, 9.8° | 43 %, 6.9° | 24 %, 7.2° |
| **E: 1 magnet, 3 sensors reading X, Y and Z** | **3 / 1** | **93 %, 7.1°** | **63 %, 4.5°** | 44 %, 3.5° |
| F: 1 magnet pointing along the bone, 2 side sensors | 2 / 1 | 56 %, 12° | 34 %, 7.4° | 19 %, 5.6° |
| G: 2 opposite magnets, 2 sensors at the ends | 2 / 2 | 54 %, 8.6° | 32 %, 8.6° | 23 %, 12° |

**Conclusions.**
- **One magnet read by sensors facing different directions beats two magnets.** Single-axis sensors that all face the same way mostly measure the gap. They can't tell the two CMC rotations apart well, and the field saturates when the thumb closes. Layouts D and E read different field components, so both rotations show up directly.
- **Distance from the joint is a trade-off.**
  - **Closer** (small r): the magnet moves less, so the field stays strong over the whole range and more of it is usable.
  - **Further:** the same slip on the soft tissue gives a smaller angle error (about 1/r).
  - **Practical choice:** r ≈ 12–14 mm puts the holder on the metacarpal shaft, clear of the joint and the wrist.
- **Mux channels:**
  - Layout **D** needs 2 CMC sensors, so the thumb uses 4 sensors. With the fingers' 12 that is **16, exactly the 16-channel mux**.
  - Layout **E** needs 3 CMC sensors, so the thumb uses 5, for **17 in total**: one sensor goes straight to a microcontroller ADC pin, or you need a second mux.
- **Slip is still the largest error** (about 4–5° at r = 14 for 1.5 mm of movement). A long, strapped T1 and calibration on each wearer matter more than which layout you choose.

**Recommendation:** **D at r ≈ 14 mm, gap ≈ 6.5 mm.**
- **What it is:** one magnet on T1 with its axis across the web space. On TS, one sensor faces it (reads X) and one lies flat beside it (reads Z).
- **Why:** it is simple, uses 2 sensors, and fits the 16-channel mux. **E** covers more of the range (63 % against 54 %) for one extra sensor and one extra channel.

## 9. Finger-style thumb base and box on the wrist (revision 10)

Scripts and sketch:
- `thumb_fingerlike_sim.py`: the finger base-knuckle layout of section 4 (2 sensors + 2 opposite-pole magnets across a flexure), applied to the thumb CMC and the wrist.
- `layout_sketch.py` → `out/preview/layout_wrist_box.png`: a plan sketch, not CAD.

| Case | Range (abduction-deviation / flexion) | Usable | Noise | Earth error | Max field |
|---|---|---|---|---|---|
| Finger base knuckle (reference) | ±15 / −15…90 | 94 % | 0.35 / 0.53° | 0.26° | 470 G |
| Thumb CMC, finger layout | ±22 / ±25 | **100 %** | 0.15 / 0.18° | 0.11° | 860 G |
| Wrist, finger layout | −20…+30 / ±60 | 80 % | 0.15 / 0.19° | 0.12° | **3600 G (saturates at large flexion)** |

**What this means.**
- **The finger-style layout is the best thumb option so far, with simple 1-axis sensors.**
  - **Slip no longer matters:** the flexure fixes the sensors to the magnets, so holders sliding on the skin don't change the reading. That was the largest error in every gap layout of sections 7 and 8. What remains is whether each holder follows its bone, the same as for the fingers.
  - **Requirement:** the thumb's A holder must sit right over the CMC on a rigid reference. That can be a rigid arm from a box on the back of the hand, or a rigid hand plate. Magnetically the two are the same.
- **New finding, for the fingers as well: the flexure must not stretch.**
  - **Sensitivity:** if the 1.5 mm flexure stretches 0.3 mm along its length, the reading shifts by 8–10° (7.6–10.3° in the three cases), because sensor and magnet are so close.
  - **Force:** TPU 95A has a modulus of roughly 25–60 MPa (from memory). So 0.1 mm of stretch, about 3°, takes only a few newtons of pull on the flexure.
  - **Implication:** the glove must not pull A and B apart. Velcro and strap tension should go into the holders, not across the flexure. This deserves a bench test with the fit-test coupon.
- **The wrist is harder mechanically than magnetically.**
  - **Magnetic:** the base-knuckle pair works, but saturates at large flexion. Use a larger a/b or h for the wrist pair.
  - **Mechanical:** the wrist's rotation centre is deep, very roughly 15 mm under the back of the wrist. So the back of the wrist lengthens about 15 mm at 60° of flexion. A short flexure cannot follow that.
  - **What it needs:** the moving holder rides on an extendable link (a zig-zag spring strip or a sliding tongue) toward the hand plate. Or accept a calibrated, approximate reading.
  - **Fit with the robot:** the ORCA uses one wrist degree of freedom. Measuring two is fine; the second is spare.

**Architectures.**
1. **V1: box stays on the back of the hand.** A rigid arm (thicker or stiffer plate) curves from the box to the thumb's A holder over the CMC. The thumb becomes a finger-style part. There are no wrist sensors unless a forearm strap carries a sensor holder. One-piece printing is still possible.
2. **V2: box on a wrist strap (see sketch).**
   - **Hand plate:** a rigid plate on the back of the hand, strapped around the palm, carries the thumb's A holder and the wrist magnets.
   - **Prints:** fingers and thumb are separate, replaceable prints.
   - **Thumb A holder:** it can be part of the plate, or a separate piece fixed rigidly to the plate (slot or screws), so a broken thumb part can be swapped.
   - **Fingers:** each needs its own anchoring (velcro on the glove) now that the strips to the box are gone.
   - **Wires:** longer wires cross the wrist; leave slack.
   - **Mux channels:** 12 fingers + 4 thumb + 2 wrist = **18**, so a second mux or direct ADC pins.

## 10. Hand module and fit test on a 3D hand model (revision 11)

**Hand model** (`hand_model.py`).
- **Source:** the rigged WebXR "generic-hand" (right hand) from the W3C `webxr-input-profiles` repository, saved as `handmodel/right.glb` (W3C Software and Document License).
- **Size:** used at scale 1.0. Wrist joint to middle-finger tip joint is 178 mm, and the breadth across the knuckles is 79 mm, so it is close to the median hand assumed in section 6 (breadth 81.5 mm).
- **Pose:** the fingers were posed to the rest fan measured from the user's photo, with linear-blend skinning. That skinning is rough at the knuckles, so trust the joint geometry more than the skin shape there.

**Module** (`hand_module.py`; `out/step|stl/module_base|lid`).
- **Contents:** the mux breakout (40 × 18 × 1.6 mm, estimated from the photo — measure it) sits on two end ledges. The XIAO nRF52840 Sense (21 × 17.8 mm per the Seeed datasheet; 4 mm height is an estimate) is stacked 3 mm above it at the little-finger end, with its USB-C port through that end wall.
- **Size:** outside 44.2 × 22.2 mm. It stands 15 mm above the skin at its centre.
- **Openings:** a front slot for the finger wires, an opening at the thumb end, and a 2-wire opening at the back for a battery on the wrist strap.
- **Bottom:** a saddle follows the 5.7 mm cross-hand arch of the back of the hand, plus a 1 mm gap for the glove. The module is tilted 6° to follow the slope toward the wrist, and the largest gap left underneath is 2.4 mm.
- **Position:** Y −38 … −60, centred at X +2. The thumb CMC joint of the model is at (−27, −57, −28), about 10 mm toward the thumb from the module's thumb end and 28 mm lower, so a thumb arm would be short.

**Placement method** (`hand_fit.py`).
- A sits on the metacarpal, B and C on the proximal phalanx, and D on the middle phalanx.
- Each flexure sits on the top of its knuckle: the point where the two dorsal skin planes meet, with the knuckle treated as a circle of radius h about the joint centre.

**Rest pose:**

| | index | middle | ring | little |
|---|---|---|---|---|
| f1 (model) X, Y, Z | −22.7, −3.7, −4.1 | 0.5, −0.5, 0 | 20.9, −7.6, −4.6 | 39.2, −18.6, −14.4 |
| f1 (layout) X, Y | −19.5, −4 | 0, 0 | 18, −4 | 34.5, −13 |
| f1→f2 (needed L) | 46.0 | 47.4 | 43.4 | 34.8 |
| L as built / L small | 51 / 38.5 | 55.5 / 41.5 | 50 / 38 | 41.5 / 31.5 |
| h MCP / PIP (skin above joint centre) | 11.6 / 7.1 | 11.0 / 7.8 | 10.5 / 6.8 | 8.1 / 6.0 |

- **Lengths:** all four needed lengths fall inside the bridge's shortening range.
- **Knuckle positions:** the model's knuckles are 10 % wider apart than the layout, and the little knuckle sits 5 mm further back.
- **Knuckle heights:** the knuckles drop away from the middle finger by 4 mm (index and ring) and 14 mm (little), from the arch across the hand. A flat one-piece print cannot follow that, which supports separate finger prints.
- **Seating:** the holders sit within about ±3 mm of the skin surface.
- **Spacing:** the gap between neighbouring parts is 9.4–12 mm at rest and 8.2–10.5 mm in a fist.

**Main finding: the parts must be able to slide, and the bridge must be able to stretch.**
- **Cause:** when a joint bends, the top of the knuckle moves away from the joint along both bones, by h·tan(θ/2) on each side. The skin path over the knuckle gets longer.
- **What the model shows** (full table in `out/fit/hand_fit.txt`):

| pose | A toward fingertip | B back along phalanx | C toward fingertip | bridge must lengthen | strip A→module must lengthen |
|---|---|---|---|---|---|
| MCP 45° | 3.4–4.9 | 3.3–4.8 | 0 | 3.4–4.9 | 1.4–5.5 |
| MCP 90° | 8.4–12.1 | 8.2–12.0 | 0 | 8.3–12.1 | 4.3–11.0 |
| PIP 100° | 0 | 0 | 7.1–9.3 | 7.0–9.3 | 0 |
| fist (90 / 100 / 60) | 8.4–12.1 | 8.2–11.9 | 7.1–9.4 | **15.3–20.7** | 4.3–11.0 |
| MCP −15° (hyperextension) | −1.0 … −1.5 | +1.0 … +1.5 | 0 | −1.0 … −1.5 | −0.3 … −1.5 |

(All values in mm.)

- **Effect on the current design:** the flat bridge can only shorten (bow) and the strips don't stretch. In a fist the part chain would therefore pull on the flexures or peel the holders off the skin.
- **Why this matters for accuracy:** section 9 found that 0.3 mm of flexure stretch already gives about 8° of error.
- **Proposed fix:** make the bridge and the A strip soft springs (a serpentine or zig-zag TPU strip), at least 25 mm of travel, with a small force. Let each holder ride on its own velcro patch.
  - The same spring bridge also covers the 38.5–55.5 mm length range for different hand sizes.
  - TPU 95A modulus is about 30 MPa (from memory), which makes the flexure about 50 N/mm axially. A spring of about 0.03 N/mm at 20 mm stretch pulls 0.6 N, which stretches the flexure about 0.01 mm, or roughly 0.3°.

Files:
- Renders: `out/fit/fit_rest.png`, `fit_mcp90.png`, `fit_fist.png` and `module.png`.
- 3D scenes: `out/fit/fit_*.glb`, which open in any glTF viewer.

## 11. Long arched bridge (revision 12)

- **Concept:** instead of a stretchable bridge, the flat TPU bridge is printed **longer** than the finger needs at rest. On the finger it arches up, and it flattens as the finger bends. That gives back the length the knuckle tops need (section 10). It stays a plain flat strip, printable in TPU.
- **Direction of the arch:** the bridge is 0.8 mm thick and 5–6 mm wide, so it can only buckle up or down. The finger blocks down, so it arches up.
- **Force:** the buckling force is small. For a clamped 0.8 × 5 mm TPU strip it is about 0.2 N (Euler estimate, TPU modulus from memory), which is about 0.004 mm of flexure compression.

**Parameters** (`finger_part.FINGERS`):
- `L_big`: 95th-percentile male rest length.
- `L_small`: 5th-percentile female rest length.
- `reserve`: the f1→f2 growth in a fist on the test hand (15.3–20.7 mm), scaled to the 95th-percentile finger and rounded up.
- `L` (as built) = `L_big + reserve`.

**Arch height and slack** (`python finger_part.py all`, cosine arch shape):

| finger | L built | bridge free length | arch at rest, 95th M (1 / 2 arches) | arch at rest, 5th F (1 / 2 arches) | slack left in a fist, 95th M / 5th F |
|---|---|---|---|---|---|
| index | 74.0 | 56.5 | 21.5 / 10.8 | 25.4 / 12.7 | 0 / 18 |
| middle | 80.5 | 63.0 | 23.7 / 11.9 | 28.2 / 14.1 | 0 / 20 |
| ring | 72.0 | 54.5 | 20.7 / 10.3 | 24.5 / 12.2 | 0 / 17 |
| little | 60.5 | 43.0 | 16.9 / 8.5 | 19.8 / 9.9 | 0 / 15 |

(All values in mm.)

**Test hand** (median, `python hand_fit.py` and `python hand_fit.py 2`; full numbers in `out/fit/hand_fit.txt` and `hand_fit_2arch.txt`):
- **Arch height:** 19–27 mm at rest with one arch, 9.5–13 mm with two. In a fist it drops to 13–17 mm (one arch) or 6.4–8.6 mm (two).
- **Slack:** the bridge never goes taut; 7–12 mm is left in a fist.
- **Neighbour gaps:** unchanged at 8.2 mm or more. The arches stand up, so they don't come closer than the holders.
- **Strip from A to the module:** built 13 mm longer, arching 14 mm at rest and 6–12 mm in a fist.

**Notes:**
- **One arch or two:** a single free arch is 17–28 mm tall. Holding the middle of the bridge down (a velcro tab, or a stitch through the glove) makes two arches of half the height.
- **No margin for the largest hand:** for the 95th-percentile male hand the bridge is exactly taut in a full fist. Add 2–3 mm to `reserve` if needed.
- **Wires:** the sensor wires along the bridge need the same slack, so let them follow the arch.
- **Part length:** the printed parts are now 81–101 mm long (A back end to D tip).
- **Superseded outputs:** the one-piece hand outputs (`hand*.step`/`.stl`, section 6) were not rebuilt. They are superseded by the separate prints and the module.
