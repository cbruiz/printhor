# The coordinate system

This document explains how printhor turns a G-code coordinate into a point of the machine: why
`G0 X0 Y0 Z0` takes the tool to one precise place, how that place is tied to the end-stops, and how
the build-time parameters and the runtime G-codes (`G28`, `G92`, `M206`, `M851`, `M218`, `M211`) move it.

In one sentence: **the end-stops are the only physical reference; the offset to origin (the homing
point) tells the firmware which G-code coordinate the tool has when it sits at the end-stops;
everything else is counted in steps from there.**

### Units convention: `_WU` and `_FU`

The postfix of the name of every geometry parameter says what kind of value it is (both in the
world unit magnitude, `WORLD_UNIT_MAGNITUDE`, millimetres by default):

| Postfix | Meaning | Parameters |
|---------|---------|------------|
| `_WU` (World Units) | A **magnitude of the machine**, not tied to any reference point: a size, a physical distance | `DEFAULT_WORLD_SIZE_FU`, `DEFAULT_WORLD_ORIGIN_WU`, `DEFAULT_UNITS_PER_WU` |
| `_FU` (Frame Units) | A **coordinate** (or a displacement) relative to the frame: to its origin `(0, 0, 0, ...)`, the point `G0 X0 Y0 Z0` addresses, or to its center | `DEFAULT_WORLD_CENTER_FU`, `DEFAULT_HOME_OFFSET_FU`, `DEFAULT_PROBE_OFFSET_FU`, `DEFAULT_Z_PROBE_POINT_FU` |

The frame is the logical (G-code) coordinate system of section 2.

## 1. Axes, orientation and units

The axes follow the right-handed ENU convention (East, North, Up), as seen from the front of the
machine:

| Axis | Positive direction |
|------|--------------------|
| X | to the right |
| Y | away from you (to the back): the nozzle towards the back of the bed, so a moving bed comes towards you |
| Z | up: the tool moves away from the bed |

The coordinates are those of the **tool tip** (nozzle, laser spot, spindle) relative to the work
(the bed). On a bed slinger the bed moves instead of the head, but `Y+` still means "the nozzle ends
further back on the bed": the bed itself moves **towards you** (to the front). Likewise, on a
machine whose bed moves in Z, `Z+` lowers the bed.

### Moving bed printers (bed slingers): Y at a glance

Seen from the front, the nozzle stays still in Y and the bed slides under it:

| | The nozzle is at | The bed is |
|---|---|---|
| Y minimum (the homing point of the usual end-stop) | the **front** edge of the bed (or a few mm in front of it: the offset to origin, `DEFAULT_WORLD_ORIGIN_WU_Y` < 0) | at the **back** |
| Y maximum | the **back** edge of the bed | at the **front** (presents the print) |
| `G1 Y+10` (relative) | 10 mm further back | 10 mm closer to you |

So the usual Y end-stop of a bed slinger (an Ender-3, a Prusa i3, a P3Steel) is at the
**minimum**, even if the switch sits at the back of the frame: it triggers when the bed reaches the
back, with the nozzle at the front edge of the bed, and `G28` moves the bed backwards.

### Motor direction or end-stop side?

Two independent settings decide how `G28` moves an axis, and they must not be mixed up:

* **Where the end-stop is** (`X_HOME_TO_MAX`, `Y_HOME_TO_MAX`): read it from where the tool is over
  the work when the end-stop triggers (table above), never from which way the motor or the bed
  happened to move.
* **Which way the motor turns** (`INVERT_X_DIR`, `INVERT_Y_DIR`, `INVERT_Z_DIR`, build time): read
  it from a short relative move before any homing (the axes about the middle of their travel by
  hand, then `G92` there, `G91`, `G1 Y10`, `G90`; printhor-studio's *Verify and adjust*,
  *Directions*, does the same): `Y+` must take the nozzle towards the back of the bed (a bed
  slinger brings the bed towards you).

If an axis moves the wrong way, its motor is wired the other way round: fix it with the
`INVERT_*_DIR` of that axis, not with the coordinates. A `G28` that runs **away** from the end-stop
is the same mistake: the motor is inverted. Switching the end-stop to the other side
(`Y_HOME_TO_MAX=true`) makes the homing go the right physical way but **mirrors the axis**: the
firmware declares the far end of the travel where the switch is, every Y is measured from the wrong
edge, and the prints come out mirrored (and the probe points land on the wrong side of the bed).

Units are the **world units** (`WORLD_UNIT_MAGNITUDE`, millimetres by default). `F` is in world
units per minute. `G90` (the default) makes the coordinates absolute and `G91` relative to the last
position. `M82`/`M83` do the same for `E`, which is not a positioning axis and is left out below.

## 2. Coordinate frames

A target goes through these frames on its way to the motors:

```
 G-code words      logical (G-code)       native (machine)        space (motors)        steps
 X Y Z (G90/G91) ──► coordinates ──M206──► coordinates ──kinematics──► coordinates ──× steps/unit──► pulses
                    what M114 reports     tied to the end-stops   Cartesian: = world
                    and soft end-stops    logical − home offset   Core-XY: A=X+Y, B=X−Y
```

* **Logical coordinates**: the ones in your G-code and the ones `M114` reports. In the code they are
  the `world_pos` of a `Position`.
* **Native (machine) coordinates**: the logical ones minus the home offset of `M206` and the offset
  of the active tool (`MotionConfig::native_from_logical`). They are the frame where the end-stops
  have fixed, configured coordinates. Without `M206` (and with the nozzle selected) both frames are
  the same.
* **Space coordinates**: the position of each actuator, after the kinematics
  (`HwiContract::project_to_space`). Cartesian: the same numbers as the world ones. Core-XY: motor
  A = X + Y and motor B = X − Y. Robots: joint angles.
* **Steps**: space units × steps per unit, where steps per unit = `DEFAULT_UNITS_PER_WU` ×
  `DEFAULT_MICRO_STEPS_PER_AXIS` (for example 10 × 8 = 80 steps/mm). `M92` changes it at runtime.

The firmware has **no absolute sensor** of where the motors are. It counts the steps it gives since
the last time the position was set (`MotorPosition`: an anchor plus the whole steps since). The
position is set by the homing (`G28`), by `G92`, and shifted by `M206`. That is why a lost step
shows up as a shift of everything printed afterwards, and why the homing is needed at all.

## 3. The parameters

All of them are per axis (`<NAME>_X`, `<NAME>_Y`, `<NAME>_Z` at build time, see the
[user guide](user_guide.md)), in world units.

| Parameter | Meaning | Runtime |
|-----------|---------|---------|
| `DEFAULT_WORLD_SIZE_FU` (**S**), *world size* | The travel of each axis, from the minimum to the maximum, which is the **printable** (machinable, engravable) area. The machine bounds | – |
| `DEFAULT_WORLD_ORIGIN_WU` (**H**), *offset to origin* | The physical distance from the world origin `(0, 0, 0)` in world units, the corner of the world size (the printable area), to the point of **minimum** travel of each axis (the homing point, where the tool is when it touches an end-stop placed at the minimum): the native coordinate of the homing point, negative when the end-stops are before the corner. Marlin's `X_MIN_POS`, `Y_MIN_POS`, `Z_MIN_POS`. Default 0 | – |
| `X_HOME_TO_MAX`, `Y_HOME_TO_MAX` | The end-stop of X/Y is at the **maximum** of the travel (Marlin's `X_HOME_DIR 1`, e.g. a Voron): the tool is at the right end (X) or over the back edge of the bed (Y) when it triggers. Not for a bed slinger whose bed homes to the back: that is the Y minimum (section 1). Z always homes downwards | – |
| `INVERT_X_DIR`, `INVERT_Y_DIR`, `INVERT_Z_DIR` | The motor turns the other way round (Marlin's `INVERT_X_DIR`...). Right when `X+` moves the head right, `Y+` the nozzle towards the back of the bed, `Z+` the nozzle away from the bed (section 1) | – |
| `DEFAULT_HOME_OFFSET_FU` (**O**), *home offset* | Where the **logical origin** of the machine is (X0 Y0 Z0 of the G-code, the origin of every Frame Units value), from the world origin (Marlin's `M206`). Applied at boot and by `M502`. Default 0 on every board (`DEFAULT_HOME_OFFSET_FU_<AXIS>`) | `M206`, saved with `M500` |
| `DEFAULT_PROBE_OFFSET_FU` (**P**) | Where the probe is relative to the nozzle tip (Marlin's `NOZZLE_TO_PROBE_OFFSET`; a negative Z means the probe triggers below the nozzle) | `M851` |
| `DEFAULT_LASER_SPINDLE_OFFSET_FU` (**L**), *laser/spindle tool offset* | On an FDM machine with a laser or a spindle (`with-laser-or-spindle` with an extruder): where the tip of that tool (the focus of the laser, the end of the bit) is relative to the probe, where it triggers (relative to the nozzle tip without a probe). Applied while that tool is selected (section 4b) | `M218 T<n>`, saved with `M500` |
| `DEFAULT_Z_PROBE_POINT_FU` | The X, Y of the bed where the probe homes Z (Marlin's `Z_SAFE_HOMING_X/Y_POINT`), in G-code coordinates. Default: the center of the travel (section 5) | – |
| `HOMING_Z_RAISE_MM` | Z raise before homing X and Y (default 10) | – |
| `Z_AFTER_HOMING_MM` | Height above the bed plane where `G28` leaves the tool (default 10) | – |
| `DEFAULT_WORLD_CENTER_FU` (**C**), *world center* | The reference point of the kinematics, from the logical origin: `S/2 − O`, the center of the world size box (computed by printhor-studio, read-only). Only the robot kinematics compute positions from it (section 8); on Cartesian and Core-XY machines it places the bed for the bed mesh (`G29`) | – |

printhor-studio draws them as two boxes (its 3D schematic), from the corner of the first one:

* the **world**, a box from its corner `(0, 0, 0)`, the origin of the axes drawn, that always
  contains the operating area and the travel: from the offset to origin (or the corner of the
  operating area, if it is further) to the end of the travel (the world size, or `H + S` on an axis
  homed towards its maximum) or of the operating area, whichever is further, plus the **margin
  after the area**, a value of the studio only (not a firmware parameter yet), how far an axis may
  travel towards a coordinate beyond the world size, which will define the soft bounds: the world
  grows with it. Its corner is its minimum, at the left (X), the front (Y) and
  the bottom (Z), in the ENU axes of section 1 (Y+ the nozzle towards the back of the bed);
* the **operating area** (the printable area of a printer: the world size S) inside it, at the
  **offset to origin** from that corner, drawn as a vector from the corner of the operating area
  (the world origin of the firmware, its front left corner) to the corner of the world. On the
  bed slinger of the SKR Mini E3 (H = −17.3, −21) it starts 17.3 mm to the right of and 21 mm
  behind the corner of the world;
* the **floor grid**, a plane through the offset to origin (not the operating area): its lines at
  whole steps from that point, over the floor of the world;
* the **end-stops** on the faces of the world box, lined up with the Z probe point (without one,
  the center of the operating area): X min on its left face and X max on its right face, at the Y
  of the probe point and Z 0 of the world; Y min on its back face and Y max on its front face, the
  side where the switch of a moving bed is (the bed goes backwards towards the lowest Y), at the X
  of the probe point and Z 0 of the world; Z min on its floor, at X 0 of the world and the Y of the
  probe point. The **homing point** is the corner where their faces meet (on a bed slinger
  with the usual end-stops: left, back, bottom).

* the **logical origin** (X0 Y0 Z0 of the G-code): the corner of the operating area moved by the
  home offset O (a dashed line when O is not 0). The Frame Units values (the Z probe point) are
  placed from it, and so are the coordinates under the pointer (those of the G-code).

The world center is a value of the geometry editor, not drawn.

The free view (3D) is a perspective; the front, side and top views are orthographic. A drag rotates
the view (the arrow keys too), a drag with Shift moves the camera (Shift and the arrow keys: the
camera goes that way, as on a map). The pad at the bottom right does both without dragging: its
mode (rotate or move), four arrows and the reset to the 3D view of the whole machine. A panel under
the views shows the coordinates under the pointer, those of the G-code: from the logical origin,
the corner of the operating area moved by the home offset (its center with a home offset of half
the world size). X, Y and Z in the 3D view (on the part under the pointer, else on the floor of the
world), without the axis an orthographic view looks along. Near a marked point (the logical origin,
the corners of the two boxes, the homing point, the Z probe point) the pointer snaps to it, as in a
CAD: the panel shows that point exactly (0, 0, 0 on the logical origin).

> **Pending alignment** with the firmware:
> * the firmware takes the travel as `H .. H + S` (sections 3 to 6: the soft end-stops, the
>   end-stop at the maximum, the center of the travel), while the studio draws the world size from
>   the world origin, `0 .. S` (the travel of an axis homed towards its maximum, `H .. H + S`, as
>   the firmware). They agree when H = 0;
> * the firmware applies `M206` as Marlin does, logical = native + O, so the logical origin is at
>   −O from the world origin, while the studio draws it at +O. They agree when O = 0.

With these, the **travel** of an axis in logical coordinates is (`MotionConfig::get_logical_travel`):

```
min = H + O
max = H + S + O
```

and the **end-stop** of an axis is, in native coordinates (`get_native_endstop_position`):

```
end-stop at the minimum (default):          E = H
end-stop at the maximum (X/Y_HOME_TO_MAX):  E = H + S
```

## 4. Homing: where the coordinates come from

Until the position is set, printhor refuses every move with `HomingRequired`. Two G-codes set it:

* **`G28`** (homing). Each axis moves towards its end-stop until it triggers; at that instant the
  firmware **declares** that the tool is at the native coordinate `E` of that axis. That is the
  only moment a G-code coordinate is tied to a physical place. Then the machine is moved to the
  post-homing position below, and its logical coordinates (native + O) become the current
  position. The motors' step counts start again from there. The park that follows is a planned
  move: its end is the planned position from the moment `G28` is answered.
* **`G92 X… Y… Z…`** declares the current position to be the given logical coordinates, without
  moving. It is useful to work without end-stops (manual positioning), but it does not tell where
  the end-stops are: the soft end-stops (section 6) keep the travel computed from H, S and O.

The sequence of a full `G28` on a Cartesian or Core-XY machine:

1. Z is raised `HOMING_Z_RAISE_MM` if its position is known (so the tool does not drag on the bed).
2. X homes, then Y: each one to its end-stop (minimum or maximum), so X = `E.x`, Y = `E.y`.
3. X and Y go to the **safe homing point** (section 5), Z homes downwards there (with its end-stop,
   or with the probe), and the plane where it triggers is the bed plane.
4. Z rises `Z_AFTER_HOMING_MM` above that plane.
5. X and Y **park** at the minimum of their travel (`H.x`, `H.y`, also for an axis homed towards
   its maximum): the head is left at a corner, out of the way. Z stays. This is a planned rapid
   move at the default travel speed (with its acceleration ramps), queued right behind the homing:
   `G28` is answered when the homing ends, while the park may still be running. `M400` waits for
   it, and `M114` already reports the parked position. A homing that fails, or is stopped
   (`M410`, `M112`), discards it.

The safe homing point (`get_native_safe_homing_point`), where Z is sampled, is:

```
X = H.x + clamp(target.x − P.x, 0, S.x)        target = Z probe point − H, or S/2 by default
Y = H.y + clamp(target.y − P.y, 0, S.y)        (P = 0 without a probe)
Z = H.z − P.z + Z_AFTER_HOMING_MM              (P.z = 0 without a probe)
```

and the native position after the homing is `(H.x, H.y, Z)`: the logical `(H.x + O.x, H.y + O.y)`,
the start of the X/Y travel. A homing of some axes parks the X/Y that moved (homed, or taken to the
safe homing point for Z), once every axis is known: `G28 X Y` before Z is known leaves X and Y at
their end-stops (no move is planned until Z is known). `G28 X` alone on an axis homed towards its
minimum ends where it is. A `G30` without X/Y right after `G28` probes at the parked corner: give
the point (`G30 X… Y…`).

The tool goes to the probe point **minus** the probe offset, so that the probe (not the nozzle) is
over it. The Z of the bed plane is `H.z` by definition: with `H.z = 0`, a nozzle touching a flat
bed is at `Z0`. With a probe, the nozzle is `−P.z` above the bed when the probe triggers.

### 4b. The laser/spindle tool of an FDM machine

An FDM build with a laser or a spindle (`with-laser-or-spindle` and an extruder) has one more tool
after the extruders: `T1` with one extruder (`T<number of extruders>`). Selected, the G-code
positions are those of **its** tip: logical = native + O + P + L, where L is its offset from the
probe (`M218`) and P the offset of the probe from the nozzle tip (`M851`). Without a probe
(`with-probe` off) L is from the nozzle tip: logical = native + O + L. `G0 X0 Y0 Z0` takes the
nozzle to the origin with `T0` and the laser/spindle to the same point with `T1`.

L is from the probe because the laser or the spindle and the probe are fixed to the carriage, and
the nozzle tip is not: a new nozzle (or one screwed in a bit further) changes the probe Z offset,
measured again with the paper (`M851 Z`), and the laser/spindle follows it with L unchanged: the
focus of the laser stays at the same height over the bed the probe measures, whatever the nozzle.

* The tool change does not move the machine: the logical position shifts by the difference of the
  offsets (`M114` reports the new tip), the next move takes the tip where the G-code says. Raise Z
  before changing tools when the tips are at different heights.
* Back to a nozzle (`T0`), the laser or the spindle is switched off first (`M5`, queued).
* `M218 T1 X Y Z` sets L (the active frame follows at once when the tool is selected), `M218` alone
  reports it, `M500` stores it (`M503` lists it), `M502` restores `DEFAULT_LASER_SPINDLE_OFFSET_FU`.
* The probe offset (`M851`) is relative to the nozzle: `G29` and `G30` probe in its frame (the tool
  frame is restored after them). A new `M851` with the laser/spindle selected moves its tip too
  (the frame follows at once, as with `M218`).
* printhor-studio measures L in *Verify and adjust* → *Laser/spindle tool*: the nozzle marks a
  sheet of paper, the tip of the tool is brought over the mark (the laser aiming with a test fire
  at 1 % of its power, `M3 S3`) and L follows from where it is. Measure it once the probe offset
  is right (*Positioning* and the paper test of *Leveling*): L is from the probe.

## 5. The center of the travel

The "center" the homing uses is the **center of the travel** of each axis, computed from the
offset to origin and the world size (and, by convention, the value of `DEFAULT_WORLD_CENTER_FU`):

```
C = H + S / 2          (native coordinates)
C + O                  (logical coordinates, what G0 would take)
```

It is the default **Z probe point**: where `G28` homes Z with the probe (minus the probe offset),
before X and Y park at the start of their travel. Set `DEFAULT_Z_PROBE_POINT_FU_X/_Y` to use
another point of the bed (in G-code coordinates).

The world size is the printable area, so this is also the center of the printable area. When the
bed does not fill the whole travel (an end-stop 17 mm to the left of the bed, for instance), the
travel, and so its center, still includes that part. printhor-studio edits the values directly (home
offset, world size, offset to origin, world center, margin after the area:
`studio-core/src/geometry.rs`).

## 6. Soft end-stops

Once homed, a target beyond the travel is **clipped** to it, as Marlin's soft end-stops
(`MotionPlanner::clip_to_travel`): `G0 X1000` ends at `X = H.x + S.x + O.x`. Z is only clipped at
the top: below the homing plane there may still be bed (probing, an uneven bed). `M211 S0` turns
them off, `M211 S1` on, and `M211` alone reports them with the current limits. They do not apply
before the homing, nor to the robot kinematics (anthropomorphic, delta), whose reachable workspace
is clamped by the kinematics itself.

## 7. A worked example: SKR Mini E3 V3, Cartesian FDM

The defaults of this board (see `hwi-boards/printhor-hwi_skr_mini_e3/src/board_stm32g0/mod.rs`),
those of an Ender 3 style printer:

| | X | Y | Z |
|---|---|---|---|
| Offset to origin H (`DEFAULT_WORLD_ORIGIN_WU`) | −17.3 | −21.0 | 0 |
| World size S (`DEFAULT_WORLD_SIZE_FU`) | 238 | 241 | 220 |
| Travel (H .. H + S), O = 0 | −17.3 .. 220.7 | −21 .. 220 | 0 .. 220 |
| Center of the travel H + S/2 | 101.7 | 99.5 | 110 |
| World center C = S/2 − O (`DEFAULT_WORLD_CENTER_FU`), O = 0 | 119 | 120.5 | 110 |
| Steps per mm (units per mm × micro-steps) | 10 × 8 = 80 | 10 × 8 = 80 | 50 × 8 = 400 |
| Probe offset P (BLTouch) | 33 | −4 | −4.8 |

The X axis, seen from above:

```
   X end-stop                bed origin                    center of the travel                  end of the travel
       │                         │                                  │                                     │
  X = −17.3 ───── 17.3 mm ───── X = 0 ──────────────────────── X = 101.7 ──────────────────────────── X = 220.7
       ◄──────────────────────────────── S.x = 238 mm ────────────────────────────────────────────────►
```

**`G28` without a probe**: X touches its end-stop, so the firmware declares X = −17.3; the same for
Y = −21. X, Y go to the center of the travel (101.7, 99.5), Z homes on its end-stop, which is the bed
plane (Z = 0), and rises 10 mm. `M114` reports `X:101.7 Y:99.5 Z:10`.

**`G28` with the probe**: the probe must be over the center, so the nozzle goes to
X = −17.3 + (119 − 33) = 68.7 and Y = −21 + (120.5 + 4) = 103.5; the probe is then at (101.7, 99.5).
It triggers when the nozzle is 4.8 mm above the bed, so the nozzle is declared at Z = 4.8 there, and
rises to Z = 14.8.

**`G0 X0 Y0 Z0`** after the homing (no probe): the target is logical (0, 0, 0); with O = 0 it is
also native (0, 0, 0); the kinematics is Cartesian, so the space target is (0, 0, 0) too. From
(101.7, 99.5, 10) the motors give

```
X: (0 − 101.7) × 80  = −8136 steps
Y: (0 − 99.5)  × 80  = −7960 steps
Z: (0 − 10)    × 400 = −4000 steps
```

and the nozzle ends **17.3 mm towards X+ from where the X end-stop triggers, 21 mm towards Y+ from
where the Y end-stop triggers, touching the bed plane**: the corner of the bed. Nothing else defines
that point: change H and the same G-code goes somewhere else.

**`M206 X5`**: the logical frame shifts 5 mm (the machine does not move): `M114` now reports
X + 5, the travel becomes −12.3 .. 225.7, and `G0 X0` goes to the native X = −5, 12.3 mm from the
end-stop. The offset is kept by the following homings, and saved with `M500`.

## 8. Other layouts and kinematics

**Origin at the center of the bed** (a CNC whose `X0 Y0` is the middle of a 300 × 300 table, with
the end-stops at the minimum): H = (−150, −150), S = (300, 300). The travel is −150 .. 150, the
center of the travel is 0, and `G0 X0 Y0` goes to the middle.

**End-stops at the maximum** (`X_HOME_TO_MAX=true`, `Y_HOME_TO_MAX=true`, a Voron): H is still the
minimum of the travel. With H = (0, 0) and S = (350, 350) the end-stops are at X = 350, Y = 350:
the homing declares those coordinates when they trigger, and `G0 X0 Y0` goes 350 mm away from them.

**Core-XY**: the coordinates and the end-stops are those of the **head** (the X end-stop is
triggered by the X of the head), exactly as above. Only the last stage differs: motor A turns
X + Y and motor B X − Y (see `printhor-hwa-common/src/kinematics/core_xy.rs`, which also explains
how to check the wiring). The feed rate (`F`) and the path accelerations (`M204`) are those of the
head along its path too, as in Marlin and Klipper: the motors move up to √2 times faster (a move
along X or Y turns both). The per-axis limits (`M203`, `M201`, the jerk) are those of the motors.

**Anthropomorphic (the robot legs of the native simulator)**: X, Y, Z are those of the foot, and
here `DEFAULT_WORLD_CENTER_FU` **is** used (this is what it is for): the G-code coordinates are relative to it, so the
kinematics receives `world + center` (`hwi-boards/printhor-hwi_native/src/board/mod.rs`). `G0 X0
Y0 Z0` is the foot at the center point of the leg, not at a corner. There are no soft end-stops: the
kinematics clamps the target to the reachable workspace.

**`DEFAULT_WORLD_CENTER_FU` on Cartesian and Core-XY machines**: every board defines it and the
firmware logs it at boot ("World center (reference zero)"), but **the kinematics computes no
position from it**. It only places the bed for the bed mesh (`G29`, `with-mesh-leveling`): the world
size box around it, within which the probed area is ([MESH_LEVELING.md](MESH_LEVELING.md)). It is
the center of the world size box, `S/2 − O`: printhor-studio computes it (read-only) from the world
size and the home offset.

## 9. Quick reference

| Question | Answer |
|----------|--------|
| Where is `X0`? | `−H.x − O.x` world units from the minimum of the X travel (from the X end-stop when it is at the minimum) |
| Where is the end-stop in G-code coordinates? | `H + O` (minimum), `H + S + O` (`X/Y_HOME_TO_MAX`) |
| Is my Y end-stop at the minimum? | Yes if the nozzle is over the front edge of the bed when it triggers (a bed slinger: the bed at the back). `M119` names it `y_min` / `y_max` |
| `G28` runs away from an end-stop? | The motor is inverted: `INVERT_<AXIS>_DIR`. Not `<AXIS>_HOME_TO_MAX`, which would mirror the axis |
| What is the travel? | `H + O` .. `H + S + O` (Z: no lower limit) |
| Where is the center? | `H + S/2 + O`: the center of the travel |
| Where does `G28` leave the tool? | Over the Z probe point (minus the probe offset), `Z_AFTER_HOMING_MM` above the bed |
| What does `G92` change? | The current logical position only, without moving; not the end-stops or the soft limits |
| What does `M206` change? | The whole logical frame (position and travel) by O, kept across homings |
| What does `M851` change? | Where the probe is relative to the tool: the X, Y parking of `G28` and the Z of the bed plane |
| What does `M218` change? | Where the tip of the laser/spindle is relative to the probe (to the nozzle without a probe): the logical frame while that tool (`T1` with one extruder) is selected |
| What does `M92` change? | Steps per unit: how many steps a world unit is, not where anything is |

## 10. Where it is in the code

| Topic | File |
|-------|------|
| Parameters and their documentation | `printhor-hwa-common/src/contract.rs` (`HwiContract`) |
| Logical / native frames, travel, end-stops, post-homing position | `printhor/src/bin/hwa/controllers/motion_control/motion_config.rs` |
| Absolute/relative targets, soft end-stops, homing plans, `G92` | `printhor/src/bin/hwa/controllers/motion_control/motion_planner.rs` |
| `M206`, `M211`, `M114`, `M218` and the tool change (`T`) | `printhor/src/bin/processing/gcode_processor.rs` |
| World ↔ space projection | `printhor-hwa-common/src/kinematics/` and each board's `project_to_space` |
| Step counting from an anchor | `printhor/src/bin/motion/motor_position.rs` |
| printhor-studio geometry (home offset, world size, offset to origin, world center, margin after the area) | `printhor-studio/crates/studio-core/src/geometry.rs` |
