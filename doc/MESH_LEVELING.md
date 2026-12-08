# Mesh bed leveling

A bed is never perfectly flat nor perfectly square to the gantry: a tilt of a few tenths of a
millimeter across the bed, or a warp in the middle of it, is enough to ruin a first layer of 0.2 mm.
The mesh bed leveling measures the bed with the probe on a grid of points and adds its height under
the nozzle to every move, so that the first layer is at the same distance from the bed everywhere.

In printhor it is the `with-mesh-leveling` cargo feature (off by default; it brings `with-probe` and
`with-z-axis`, and needs a Cartesian or Core-XY machine), the `G29` G-code that probes the mesh and
`M420` that applies it, as Marlin's bilinear leveling (`AUTO_BED_LEVELING_BILINEAR`).

## 1. Using it

```gcode
G28            ; home: Z0 is where the probe triggers at the safe homing point
G29            ; probe the grid, apply the mesh and report it
M500           ; keep it (EEPROM): it survives the reboot, applied or not as it was
```

Then, in the start G-code of the slicer, either probe a new mesh before every print (`G28` + `G29`,
a minute or two with a 3×3 grid) or apply the stored one (`G28` + `M420 S1`). `M420 S1` fails
(`echo:?Bed leveling needs a mesh`) when there is none: a print does not start on an unleveled bed
by mistake.

| Command | Effect |
|---|---|
| `G29` | Probes the grid (rows from the front, serpentine), each point as `G30` does (`Bed X: Y: Z:`, the travel between the points at the default travel speed), then applies it, parks the head at the start of the X/Y travel (as `G28`) and reports it as `M420 V`. Needs the machine homed. A probing that fails leaves no mesh |
| `M420 S1` / `S0` | Applies the mesh / not. The motors do not move: the logical Z (`M114`) changes instead |
| `M420 Z<h>` | The fade height (mm): the correction fades out up to it. `Z0`: it never fades |
| `M420 V` | Reports the mesh: the probed area (`echo:Mesh X:min..max Y:min..max`) and the grid (`Bilinear Leveling Grid:`, the rows from the front, the heights with three decimals) |
| `M500` / `M501` | Store / restore the mesh, its state and the fade height |
| `M502` | No mesh (the defaults), not applied |
| `M503` | `M420 S<0/1> Z<fade>` |

The state is reported after every `M420` (`echo:Bed Leveling ON`/`OFF`, `echo:Fade Height`).
`M115` reports the capabilities `AUTOLEVEL` and `LEVELING_DATA`.

### Build-time parameters

| Parameter | Default | |
|---|---|---|
| `MESH_LEVELING_POINTS_X`, `MESH_LEVELING_POINTS_Y` | 3, 3 | The points of the grid along each axis (2 to 15). Each point takes 4 bytes of RAM and of EEPROM |
| `MESH_LEVELING_INSET_MM` | 10 | The margin of the probed area to the edges of the bed (the world size box) |
| `MESH_LEVELING_FADE_HEIGHT_MM` | 10 | The default fade height (`M420 Z`) |

The probed area is the bed within the margin where the probe can go, centered on the world center.
The bed is the world size box (`DEFAULT_WORLD_SIZE_FU`) around the world center
(`DEFAULT_WORLD_CENTER_FU`, the middle of the bed: printhor-studio sets it so); on an FDM, from X0 Y0
when the offset to origin (`DEFAULT_WORLD_ORIGIN_WU`) puts the corner of the bed there. With a probe
offset (`M851 X Y`), the nozzle must reach the point minus the offset within the travel, which limits
the side the probe can not get to; the opposite side gives up as much, so that the middle of the
grid stays on the world center (the Z homing point, `DEFAULT_Z_PROBE_POINT_FU`, by default: its
height reads about 0). Marlin's bilinear `G29` clips each side on its own instead, which moves the
middle of the grid off the center. The travel itself is not the bed: it reaches the end-stops,
which may be off the bed (an offset to origin of −18 mm puts the end-stop 18 mm before X0). For
instance, a 220 × 220 bed with the end-stops at X −18.2 and Y −21 and the probe at X +33 Y −4 is
probed over X 14.8..205.2 (the probe reaches 14.8 on the left, 95.2 mm from the center) and Y
25..195 (the probe reaches 195 at the back, 85 mm from the center), as `echo:Mesh` reports it in
`M420 V`; outside it, the height of the nearest edge applies. A probe that can not reach the
center leaves no area (`?Mesh area out of reach`). A 3×3 grid is enough for
a tilted bed (a plane is exact with 2×2); a warped bed (a bowl, a twist) needs 5×5 or more.

## 2. How it works

### The heights

Each point is probed as `G30` does: its height is the one of the bed above the plane the homing
found (where the probe triggered at the safe homing point), so the height at that point is about 0.
The probe offset `M851 Z` is not part of it: it only moves the plane, the same for every point.

The mesh is not applied while probing (`G29`, `G30`), as Marlin: the probe measures the bed, not
what is left after the leveling.

### The correction

Between the points of the grid, the height of the bed $h(x, y)$ is bilinear: in the cell
$[x_i, x_{i+1}] \times [y_j, y_{j+1}]$, with $u = (x - x_i)/\Delta x$ and $v = (y - y_j)/\Delta y$,

$$
h = (1-u)(1-v)\,h_{i,j} + u(1-v)\,h_{i+1,j} + (1-u)v\,h_{i,j+1} + uv\,h_{i+1,j+1}
$$

Outside the probed area, the height of the nearest edge (Klipper's behaviour: Marlin extrapolates,
which may go far off near the corners of the bed).

The correction fades out with the height, as Marlin's `ENABLE_LEVELING_FADE_HEIGHT`, so that the
part ends flat however tilted the bed: with a fade height $H$,

$$
z_{motors} = z + h(x, y)\,\max\!\left(0,\ 1 - \frac{z}{H}\right)
$$

### Where it lives: the projection to the motors

The correction is added where a position becomes the steps of the motors (the projection of the
world coordinates to the space of the motors), and taken out in the inverse projection (from the
motors to the world: the position after a homing, a probing, a stop). So:

* The logical position (the G-code coordinates, `M114`) is the leveled one: `G1 Z0.2` is 0.2 mm
  above the bed wherever it is, and the relative moves, the soft end-stops and the reports see a
  flat bed.
* Applying the mesh or not (`M420 S`, `G29`, `M501`, `M502`, the fade height) does not move the
  motors: the current and the planned positions are rebased (their logical Z follows the new
  correction), once the queued moves are done.
* The homing keeps the state of the leveling (as Marlin's `RESTORE_LEVELING_AFTER_G28`): it starts
  from where the motors are and ends at the logical position of its end.

The inverse projection solves $z$ from $z_{motors}$: below $H$ the correction is linear in $z$, so
$z = (z_{motors} - h)/(1 - h/H)$ there; from $H$ up there is nothing to correct ($z = z_{motors}$,
both pieces meet at $H$). Without a fade, $z = z_{motors} - h$.

### Splitting the moves

A move is a straight line in the motors: its Z correction goes linearly from one end to the other.
On a tilted bed (a plane) that is exact; on a warped bed the line would leave the mesh in the
middle of a cell. The moves are split where they cross the lines of the grid, but only as much as
needed: the crossings are merged greedily while the line between two of them stays within 0.01 mm
(1/20 of a 0.2 mm layer) of the mesh at every crossing and at the middle of every cell in between.
A flat or tilted bed needs no split at all; a bowl splits the long moves in a few pieces.

The pieces are planned as one move (the extrusion shared by their length), chained by the
look-ahead as any other moves. With the mesh applied, the moves of a host are planned on the motion
core (SKR Pico), as the arcs.

## 3. Verification

* Unit tests (`bed_mesh.rs`): a plane interpolated exactly and held outside the grid, the fade and
  its inverse, an invalid mesh never applied, the persistence, the splitting of a warped bed.
* Integration scenario `T45` (native simulator, `with-mesh-leveling`): the simulator has a tilted bed
  under the probe; `G29` measures it (each height within 0.01 mm of the surface), the nozzle follows
  it at a logical `Z0.3` at the corners, half the correction at half the fade height and none above
  it, `M420 S0` leaves the motors where they are, `M500`/`M502`/`M501` and `G30` with the mesh
  applied.
