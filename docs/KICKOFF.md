# Kickoff: putting a new game in the simulator

On kickoff weekend you can have the new field, its game pieces and its scoring in the simulator
in an afternoon, with no programming. A game is a **game pack**: a folder holding a text file,
`game.json`, that lists the field's shapes, where pieces start, where human players hand pieces
in, and where pieces score. If the game has a new piece, a second file, `pieces.json`, describes it.

You need: the game manual, the field drawings (FIRST posts them at kickoff), WPILib's AprilTag
field layout for the year (it gives exact places for most field elements), and a text editor.
Any editor works; one that checks JSON (VS Code, Notepad++) helps.

## 1. Start a pack

1. Open the simulator, go to **Field**, and press **New game pack**. It makes a folder called
   `new-game` in your game packs folder, with a small working example in it, and opens the folder.
2. Rename the folder (for example `my-game-2027`). Open `game.json`. Change `"id"` to the same
   name and `"name"` to the game's name.
3. In the simulator, press **Reload** and pick your game in the **Game** list. You'll see the
   example field. Every time you save `game.json`, press **Reload** to see your changes.

If something in the file is wrong, the Field panel says what and where ("game.json line 40,
column 7: ..." or "zone 'Goal': every size must be more than 0"). Fix it, save, Reload.

### Robot size checks in the archetype builder

Choose the game beside **Test drive**. The builder uses the first listed field piece for practice.
To add size checks, copy the appropriate dimensions from the new manual into an optional
`robot_size` section of `game.json`. For example, the REBUILT pack uses these values in metres.

```json
"robot_size": {
  "perimeter": 2.794,
  "start_height": 0.762,
  "start_extension": 0.0,
  "extension": 0.3048,
  "operating_height": 0.762,
  "one_side": true,
  "weight": 52.1631,
  "weight_with_bumpers": 61.235,
  "source": "https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm"
}
```

Use `perimeter` for the maximum distance around the chassis. Use `start_extension` and
`extension` for maximum horizontal reach beyond it at the start and while operating.
`weight` is the inspection limit in kg, without bumpers and battery (R103), and
`weight_with_bumpers` is the limit with bumpers on (R408). Omit either if the season has none.
Omit `operating_height` if height depends on the robot's location. Set `one_side` when a
robot may extend over only one chassis edge at a time. While the rules are unknown, omit
`robot_size` and the builder will show measurements with limits marked unavailable.
Use **Reload game packs** in the builder's game menu after edits.

The checks measure individual poses on a flat floor using the modeled parts and rectangular
chassis. Check transitions, location-specific rules, tolerances and inspection exceptions
against the season manual. The built-in profiles use R102, R104 and R105, plus R106 and
R107 for REBUILT. [REEFSCAPE manual](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm)
and [REBUILT manual](https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm).

## 2. Where things are

Everything is in **metres** and **degrees**. To turn inches into metres, multiply by 0.0254.

- The middle of the field is `0, 0`.
- **x** runs the length of the field: the blue alliance wall is at minus half the length, the red
  wall at plus half.
- **y** runs across: plus is to the left of a blue driver looking out at the field.
- **z** is up from the carpet.

WPILib's field coordinates (and its AprilTag layout) start at the blue wall's right-hand corner.
To turn one of those into ours: **x = WPILib x - length / 2**, **y = WPILib y - width / 2**,
z the same.

A position is `[x, y, z]`. A shape's turn is `"euler_deg": [0, 0, 30]`: the last number turns it
about the vertical, which is the only one most things need. (The first two tilt it about x, then
y, before that.)

Most games are the same for both alliances, turned half round the field's middle. Write the blue
half and add `"mirror": true` to each thing: the red copy is made for you, with "Blue" in its name
changed to "Red". (`"mirror_color"` gives the copy its own colour.)

## 3. The field

### Add a field model from STEP

Place a self-contained `field.glb` beside `game.json`. The archetype’s **Season field** and the **Field** workspace both load it. The GLB supplies the drawing. The `statics`, `zones` and `feeders` in the game pack still define contacts and scoring. Use **Reload game packs** after replacing either file.

To convert a new competition STEP, run the field converter with the Python environment for `tools/cadread` (cadquery-ocp). For a centred, Z-up STEP with blue at positive X, use:

```sh
python tools/field_cad.py Field.step field.glb --up z --blue-at positive-x
```

The converter expects the input origin at field centre on the carpet. It keeps assembly placements, shares repeated meshes and omits small hardware. Use `--omit` with the CAD names of the game pieces so the simulator can move its own pieces. In the output, units are metres, +Y is up, +X points from blue toward red and −Z is blue’s left. Check the carpet height and both alliance ends against the pack. An optional `practice_start` with the same format as `start` can give a test robot a clear pickup lane.

The bundled visuals come from FIRST’s full competition assemblies. REEFSCAPE uses Y-up and blue at negative X. REBUILT uses Z-up and blue at positive X. Their extracted STEP SHA-256 hashes are recorded inside the GLBs. The converter gives clear guardrail sheets and carpet display materials. The models omit the CAD’s stationary game pieces. [REEFSCAPE STEP archive](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025Field-STEP.zip) · [REBUILT STEP](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/FE-2026-rev-rebuilt-playing-field.step)

### Add a scoring reference to the 2D drawing

For a scoring reference in the archetype drawing, add an optional `design_reference` to `game.json`. Give it a `name` and a `side` and `top` view. Each view contains `contours` (closed paths) and optional `labels` with `text`, `at` and an optional leader endpoint `tip`. Use metre coordinates from the front bumper aligned with the structure, at carpet height. The axes are forward/up for Side and forward/left for Top. The REEFSCAPE pack includes a working example.

### Define the field contact shapes

```json
"field": { "length": 16.541, "width": 8.069, "carpet_friction": 1.0 },
```

Length and width are the carpet's, from the field drawings. Leave the friction at 1.0 unless the
manual says the carpet changed.

## 4. Field elements: `"statics"`

Each element is a box or a cylinder, placed by its middle:

```json
{ "name": "Blue HUB", "shape": { "box": { "size": [1.194, 1.194, 1.829] } },
  "pos": [-3.641, 0, 0.914], "color": "#3b6fc4", "mirror": true, "mirror_color": "#c94f4f" }
```

- `"box"`: `"size"` is its full length, width and height (x, y, z) before turning.
- `"cylinder"`: `"radius"` and `"length"`; it stands upright unless you tilt it with `euler_deg`.
- A ramp: a thin box tilted with `"euler_deg": [0, 15, 0]`.
- `"ghost": true` draws it without it being solid (tape lines, zone markings).
- `"bore": true` on a post means a hollow game piece slides down over it.

Keep it simple. Robots and pieces only meet the outside of these shapes, so a few boxes in the
right places beat a detailed shape in the wrong one. Walls go just outside the carpet. A goal that
pieces fall into is an open box: four thin walls and a floor, not one solid block.

## 5. New game pieces: `pieces.json`

Skip this if the game reuses a piece the simulator knows (CORAL, ALGAE, FUEL). Otherwise, put a
`pieces.json` beside `game.json`:

```json
{ "pieces": [
  { "id": "widget-2027", "name": "WIDGET", "game": "2027",
    "shape": { "sphere": { "d_in": 7.0 } },
    "mass_kg": 0.30, "surface": "foam", "law": "rigid",
    "color": "#ff8800", "source": "2027 manual section 5.3", "measured": false }
] }
```

- **shape**, in inches: `{ "sphere": { "d_in": ... } }`, `{ "cylinder": { "d_in": ..., "length_in": ... } }`,
  `{ "tube": { "outer_d_in": ..., "inner_d_in": ..., "length_in": ... } }` (hollow) or
  `{ "box": { "x_in": ..., "y_in": ..., "z_in": ... } }`.
- **mass_kg**: weigh one, or take it from the manual.
- **surface**: what it's made of, for grip: `"pvc"`, `"foam"`, `"playground-rubber"`, or anything
  else for a middling grip.
- **law**, how it squashes:
  - `"rigid"`: hard (plastic pipe, wood);
  - `{ "inflated": { "psi": [0.5, 1.0, 1.5], "choice": 1, "skin_n_per_m": 400 } }`: a ball
    (the pressure in use is `psi[choice]`);
  - `{ "foam": { "k0_lb_per_in": 20, "xc_in": 1.0 } }`: foam (from a press test: lb per inch when
    first squeezed, and the squeeze in inches over which it gets about 2.7 times firmer).
- **source** says where the numbers came from; **measured** is `true` once you've tested a real one.

## 6. Pieces on the field at the start: `"pieces"`

```json
{ "piece": "fuel-2026", "pos": [-7.4, 1.5, 0.08], "grid": [4, 6], "spacing": [0.16, 0.16], "mirror": true }
```

`pos` is the first piece's place (z is about the piece's radius, so it sits on the carpet).
`"grid": [4, 6]` makes a block, 4 along x and 6 along y, `spacing` metres apart. Leave out `grid`
for a single piece. A tube lies on its side unless you add `"upright": true`; `"yaw_deg"` turns it.

## 7. Human players: `"feeders"`

A feeder is a HUMAN PLAYER handing pieces to a robot that comes to it:

```json
{ "name": "Blue OUTPOST", "piece": "fuel-2026", "alliance": "blue",
  "pos": [-8.1, -3.4, 0.9], "dir": [1, 0, -0.2], "speed": 2.0,
  "interval": 1.0, "reach": 1.5, "stock": 24, "mirror": true }
```

`pos` is where the piece appears; `dir` the way it's sent and `speed` how fast (m/s); `interval`
the fewest seconds between pieces; `reach` how close (m) a robot has to be; `stock` how many this
feeder holds (each has its own: REEFSCAPE's 57-60 CORAL per alliance are split between its two
CORAL STATIONS, 29 each).

Like a person, a feeder waits for the robot: it hands a piece over once the robot has stopped
within `reach` (slower than 0.3 m/s), not while the robot already holds a piece of that kind, and
not while the last piece it sent is still falling or rolling. A piece that misses and lands on the
carpet is the robot's to pick up. A piece that leaves the field is out of play; it doesn't go back
into a feeder's stock.

## 8. Scoring: `"zones"`

A zone is a box. A piece of the right kind in it scores:

```json
{ "name": "Blue HUB", "alliance": "blue", "piece": "fuel-2026",
  "center": [-3.641, 0, 1.7], "size": [1.0, 1.0, 0.4],
  "auto_points": 1, "teleop_points": 1, "capacity": 1000,
  "exit": { "pos": [-3.0, 0, 0.8], "dir": [1, 0, 0], "speed": 1.5 }, "mirror": true }
```

- `capacity`: how many it can hold and count (a branch holds 1; a goal pieces fall through, lots).
- `"sides"`: a zone that isn't a box. `"sides": 6` makes it a regular six-sided prism, like the
  REBUILT HUB's hexagonal opening: a corner points along the zone's x (turned by `euler_deg`),
  `size[1]` is the distance across its flats and `size[2]` its height (`size[0]`, corner to corner,
  is only used to draw it).
- **Where to put the box.** A piece counts the moment its centre is inside. When the manual says a
  piece counts once it has gone *through* something (REEFSCAPE's PROCESSOR counts ALGAE "passed
  through the opening"), build the opening from statics and put the zone behind it, not in front.
  A ball rolled against the wall under the opening then doesn't score; one pushed through does.
- `"exit"`: for a goal that gives pieces back (a HUB, a processor): each piece is counted, then
  sent out from `pos` along `dir` at `speed`. Without `exit`, a scored piece stays where it
  scored.
- `"seat"`: for a place a piece is put (a branch, a peg). In Concept, letting go of a piece within
  `tolerance` metres of `pos` puts it there, turned by `euler_deg`, and scores it (the scoring
  assist):

  ```json
  "seat": { "pos": [-3.55, 0.16, 1.83], "euler_deg": [0, 0, 0], "tolerance": 0.2 }
  ```

  In Full, nothing is assisted: a piece that comes to rest within 12 cm of a seat scores.

Points that change during a match (bonuses, a goal that's only sometimes active) and points for
climbing aren't modelled yet: give each zone its usual points.

## 9. Timing, tasks and limits

```json
"timing": { "auto": 20, "pause": 3, "teleop": 140, "grace": 3, "phases": [
  { "name": "TRANSITION SHIFT", "seconds": 10 }, { "name": "SHIFT 1", "seconds": 25 },
  { "name": "SHIFT 2", "seconds": 25 }, { "name": "END GAME", "seconds": 80 } ] },
"start": { "pos": [-4.2, 0], "yaw_deg": 0 }
```

`timing` is in seconds. `pause` is the gap between AUTO and TELEOP, when robots are off. `grace` is
how long pieces still count after AUTO and after TELEOP; the endgame is judged then too. `phases`
are the parts of TELEOP, and must add up to it. Leave them out if TELEOP is all one.

`start` is where your robot starts (x, y) and which way it faces (0 is toward the red wall).

**A goal that only counts some of the time.** Put this in its zone. It counts in every `always`
phase, and in every other one of its `turns`. The alliance that scored more in AUTO sits the first
turn out. That's how REBUILT's HUBS work.

```json
"active": { "always": ["AUTO", "TRANSITION SHIFT", "END GAME"], "turns": ["SHIFT 1", "SHIFT 2"] }
```

**What the robot itself does for points.** `auto_points` are for having done it when AUTO ends, and
`points` when the match does. In a `group`, only the best one counts.

```json
"tasks": [
  { "name": "LEAVE", "alliance": "blue", "auto_points": 3, "mirror": true,
    "does": { "leave": { "center": [-6.0, 0], "size": [0.05, 8.069] } } },
  { "name": "PARK", "alliance": "blue", "group": "ENDGAME", "points": 2, "mirror": true,
    "does": { "park": { "center": [0, 3.0], "size": [1.2, 2.0] } } },
  { "name": "Climb", "alliance": "blue", "group": "ENDGAME", "points": 10, "mirror": true,
    "does": { "climb": { "at": [[-7.2, -0.3]], "reach": [0.35, 0.75], "grab": [[0.66, 0.8]], "rise": 0.02 } } }
]
```

- `leave`: the bumpers are clear of an area, such as the starting line.
- `park`: the bumpers are at least partly in an area.
- `climb`: a climber's hook comes down onto something at one of the `at` places (within `reach` of
  it, along x and y) with its tip at one of the `grab` heights (low and high). Its motor then has
  to lift the robot by `rise`.

**Limits and ranking points.** `held` is the most of a piece a robot may hold. A ranking point needs
`at_least` that many scored in `each` kind of goal, or in all the goals in `total`, or that many
points from a group of tasks (`task_points`). Goals go by the start of their names.

```json
"limits": [ { "piece": "widget-2027", "held": 1 } ],
"ranking": [ { "name": "GOAL RP", "at_least": 20, "total": ["goal"] },
             { "name": "ENDGAME RP", "at_least": 16, "task_points": "ENDGAME" } ]
```

A key the app doesn't know is listed in the Field panel, so a spelling slip shows up. To leave
yourself a note, start its key with `_`.

## 10. Check it

1. Press **Reload**. Fix anything the Field panel lists.
2. Drive round the field. Does the robot fit where the manual says it should? Do pieces sit on
   the carpet?
3. Score a piece in each zone and watch the score and the cycle log.
4. Start a match and let it run out. Does the clock go through every phase? Does the match card
   count what it should?
5. Put a Concept robot on it and time a few cycles.

When it works, zip the folder to share it. Anyone with the simulator puts it in their game packs
folder and presses Reload.

The REBUILT (2026) pack that comes with the simulator was made by following this guide; its
`game.json` (in `assets/games/rebuilt-2026/` in the source) is a full example.
