# How the simulator should work

This is the behaviour spec for the FRC Prototype Simulator. It says what the simulator should do for
a team, how we'll know it does, and where it stands on 22 December 2026. `PLAN.md` holds the
decisions and the history; the guides in `docs/` say how to do things. When the app and this spec
disagree, either the app has a gap (section 15 lists them) or the spec is wrong. Fix whichever it is.

Each requirement ends with **Today:**, which says how far the app meets it now. Where a requirement
can be checked, it says how:

- **Test:** an automatic test, run in CI.
- **Sum:** a closed-form number the simulation must match.
- **Person:** someone tries it.

## 1. What a team gets out of it

Every question a team brings to the simulator is one of five, roughly in the order a season asks
them.

| | Question | When | Answered by |
|---|---|---|---|
| 1 | **Is it legal?** Does it fit the starting box, stay inside the extension limit, make weight, and hold only what the rules allow? | Kickoff weekend, and after every change | Size checks, the weigh-in, rule warnings during a match |
| 2 | **Does it get the piece?** From which angles and speeds, how quickly, and how hard must it squeeze? | Prototyping | The Bench, Full physics |
| 3 | **How fast does it cycle, and what is a match worth?** | Kickoff weekend for archetypes, design review for details | The autopilot benchmark, matches |
| 4 | **What does it cost the robot?** Battery sag, brownouts, the main breaker, motor heat, tipping | Design review | The electrical and heat models, the tip margin |
| 5 | **Which design is better, and how sure are we?** | Every decision | Variants run on the same script, with their spread and trust |

Every answer says how far to trust it (section 9). A design tool that is confidently wrong is worse
than none.

## 2. Principles

1. **Repeatable.** The same robot, script and seed give the same numbers. A difference between two
   designs then comes from the designs, not from luck or driving. Anything random, such as a
   feeder's throw or where a piece starts, comes from a seed that's shown with the result.
2. **Honest.** Every input is measured, published, estimated or guessed (9.1). Every result names
   the weakest input it rests on, beside the number, not in a footnote.
3. **The rules are part of the model.** Size, extension, weight, piece limits and scoring windows
   are checked while the robot drives, not only in a drawing.
4. **Real time on a team laptop.** One robot on a full field in Full physics runs at least as fast as
   real time on a 4-core laptop. Concept is fast enough for six robots at once (section 14).
5. **Lose nothing.** Edits can be undone, and projects save themselves. Changing a template keeps
   the student's own edits. A background job that fails says so.
6. **Plain words, and the manual's names** (CORAL STATION, ROBOT PERIMETER), so the app and the
   manual read alike.

## 3. Day one

A student new to the app should get through this in ten minutes with only the README:

1. **On Home, pick the season, then a starter.** *Today:* works.
2. **The robot opens legal.** The size panel reads "Starting limits · Within modeled limits".
   *Today:* partly. "Arm, wrist and claw" was fixed in 4441a0e. "Elevator, claw and ground intake"
   still starts with its intake 17.1 in. and its claw 7.0 in. outside the ROBOT PERIMETER, where
   R102 allows nothing but bumpers (G1).
3. **Drive it at once, change a number, and see it change while it runs.** *Today:* works.
4. **Score one piece in practice.** *Today:* works, with Concept's scoring assist.
5. **Start a match.** It runs to the pack's timing (REEFSCAPE: 15 s AUTO, 135 s TELEOP), scores
   with the manual's points, and logs each cycle. *Today:* works. "Start a match" from Ctrl+K didn't
   start one until 4441a0e.
6. **At the buzzer, a match card.** It shows:
   - points by source;
   - cycles by kind, with their median and spread;
   - time spent waiting at a station, and time with nothing held;
   - energy used and the lowest voltage;
   - any rule warnings, such as "over the extension limit for 3.2 s".

   *Today:* not yet (G22).
7. **Make a variant, change one thing, and compare.** Run the same benchmark on both and read the
   difference. *Today:* not yet. Analyze compares recorded runs, but there are no variants and no
   benchmark (G23, G24).

**Person:** a new student does steps 1 to 5 in ten minutes.

**Test:** every match starter passes its game's starting checks, and its operating checks at each
of its presets (`starters_start_inside_their_games_limits`). It skips the elevator starter until G1
is fixed.

## 4. The robot

### 4.1 Two levels of physics

| | Concept | Full |
|---|---|---|
| For | Kickoff week: which archetype | Before cutting metal: does this design work |
| Getting a piece | It's held a set time after it enters the pickup zone with the rollers running inward | Rollers grip, squeeze, pull and slip |
| Holding a piece | It rides at the holder as part of the robot | Held by friction, and can slip out |
| Scoring | Let go near a seat, and it's seated and counted (the scoring assist) | Counts only if it really lands and comes to rest |
| Joints, motors, battery, drivetrain | Simulated | Simulated |

Each mechanism picks its own level, so a robot is upgraded one mechanism at a time.

- **A result says which level made it.** Concept cycle times are for comparing archetypes. Full
  currents and forces are for comparing wheels and squeeze (9.3). *Today:* partly. Each mechanism
  shows its level, but results don't.
- **A held Concept piece moves like part of the robot**, with both its weight and its inertia at its
  holder. *Today:* weight only (G17).

### 4.2 Templates

A template (elevator, arm, wrist, telescope, intake, claw, shooter, turret, climber) turns a few
numbers into a working mechanism. It should guarantee these:

- **It works when added**, with motors, joint limits, presets and buttons. *Today:* works.
- **Editing keeps what you did.** Changing a template number rebuilds the mechanism, with three
  rules:
  - Each part keeps its role (its id), so presets and buttons still drive the same thing.
  - Each field the student set by hand (gains, current limits, coast, names, masses) is kept.
  - The template's new numbers reach every field the student left alone.

  *Today:* works since 31c6c73. Before that, ticking "Pivots out" gave the roller motor's id to the
  new pivot motor, so the triggers drove the pivot. Every rebuild also threw away the student's
  tuning.

  **Test:** `pivots_out_keeps_roles_edits_and_bindings`,
  `a_rebuild_takes_new_numbers_where_the_owner_left_them`, `a_new_frame_moves_mechanisms_and_keeps_edits`.
- **Legal by default.** Placed on the default chassis, a template's stowed pose fits the game's
  starting box, or the template says why it can't. *Today:* no for the intake (G2). Folded to 100°,
  "Pivots out" still sits 8.1 in. outside the perimeter. Its pivot is over the bumper, and the parts
  below the pivot swing forward as it folds. A legal over-the-bumper intake pivots from inside the
  ROBOT PERIMETER and folds back past vertical.
- **Every option does something.** *Today:* the elevator's rigging setting is ignored (G4). The
  two riggings should behave differently:
  - **Cascade:** every stage moves at once, the carriage fastest, and the motor carries every stage
    the whole way.
  - **Continuous:** the carriage rides up first, then each stage in turn, and the load steps up as
    each one joins.
- **Its parts are the size the numbers say.** *Today:* two gaps. Wheel sizes come from the built-in
  library only, so a custom wheel is built 2 in. across (G5). The shooter's hood sits 3 cm from
  where its numbers put it (G6).

### 4.3 Weight

- **Three weights, all shown.** *Today:* works.
  - **At inspection:** what R103 counts, without bumpers and battery. At most 115 lb in 2025 and 2026.
  - **With bumpers:** what R408 counts, without the battery. At most 135 lb.
  - **As it drives:** bumpers and battery on. The physics uses this one.

  The game pack gives the limits. A weight over its limit turns yellow and says by how much.

  **Test:** `inspection_leaves_out_bumpers_and_battery_and_holds_the_seasons_limits`.
- **Starters weigh what robots like them weigh.** A light robot accelerates harder and is easier to
  push, so its cycle times are optimistic. *Today:* the default base is 60 lb at inspection, and the
  elevator starter drives at about 124 lb. The battery is MK's 6.0 kg. The 15 lb bumpers and the
  base's 60 lb are estimates, so weigh yours.

### 4.4 Drivetrain

- **Traction-limited swerve on carpet.** Motors are current-limited, and the battery's sag feeds
  back to them. *Today:* works.
- **Each wheel grips with its own share of the weight**, and that share moves under acceleration:
  a tall robot braking hard unloads its rear wheels. *Today:* each wheel gets an equal share (G9).
- **On a ramp or BUMP, each wheel grips and pushes along the slope.** *Today:* the robot climbs over
  a REBUILT BUMP (a gate checks it), but wheel grip and push are worked out as if the floor were flat
  (G10).
- **Sum:** three checks. *Today:* the drivetrain gate only checks that top speed lands between 3.8
  and 5.0 m/s.
  - Free speed within 3 % of the module's free speed less the drivetrain's losses.
  - Acceleration from rest within 5 % of the traction limit (μg) or the motor limit, whichever is
    lower.
  - Tip margin within 2 % of the static closed form: half the track over the height of the centre
    of mass, in g.

### 4.5 Creating a robot

**The problem.** The app had two builders, "Archetype builder" and "Build". They named the same
mechanisms differently, and a robot started in one couldn't reach the other's tabs: an archetype
could never go on the Bench, play a match or be analyzed. Students also met a list of mechanisms
before they knew which one they needed.

**One place to build.** Every robot has the same tabs: Home, Build, CAD, Bench, Field, Analyze. Build
always has the same three areas:

| Where | What's there |
|---|---|
| Left | **Your robot**: what's on it, nested by what rides on what. **Add**: the three layers below |
| Middle | The robot, from the side, from the top, or live in 3D. The checks (size, weight, what's missing) sit in one strip above it |
| Right | The thing you clicked: a few plain numbers first, everything else under **All settings** |

Build has three steps across the top: **Design**, **Controls**, **Drive**.

**Three layers, each one a way in.** Every layer makes the same kind of thing, so a student can start
at any layer and go down one whenever they want more say.

1. **Jobs: "What should it do?"** The list comes from the game pack: get a piece off the floor, take
   one from a station, carry a lot, score in each goal, climb. Each job shows whether the robot
   can do it yet. Clicking a job offers ways to do it, each with a reason, and one click adds the
   whole thing sized for that piece and that goal. A new game's pack makes its own jobs, so this
   works on kickoff day.
2. **Mechanisms: "Which one?"** A catalogue grouped by purpose: Get, Move, Store, Score, Climb. Each
   mechanism arrives sized for the piece chosen at the top.
3. **Parts: "My own."** Bare panels, tubes, rollers, pivots and slides. Anything can ride on
   anything. **Draw a panel** lays one down with a drag, so a hopper is four drags.

**Going down a layer: Split into parts.** A hopper, claw, indexer or intake turns into the panels,
rollers and pivot it's made of, in the same places and on the same buttons. From there each part is
the student's own.

**Suggestions say why, and can be tested.** A suggestion gives its reason ("CORAL is hard, so soft
wheels", "rollers at twice your top speed"). Its numbers come from three places:

- published rules of thumb: rollers move at least twice as fast as the robot, and hard pieces want
  soft wheels while squishy ones want firm rollers;
- the piece's and the goal's own sizes, from the library and the game pack;
- the app's own physics, for squeeze, where no source gives a number. **Find the best on the Bench**
  runs the candidates and offers the winner.

**Pieces go somewhere.** Each mechanism can hand its pieces to the next: intake to hopper to shooter.
Adding a mechanism connects it to the ones it obviously belongs between, and the inspector shows and
changes the connection. In Concept a hand-off takes time that grows with distance.

**Tests:**

- every job in every built-in pack has at least one way, and adding it makes the job read as done;
- every suggested intake and claw gets its piece on the Bench, in Full;
- splitting a mechanism into parts moves nothing and keeps its buttons;
- every mechanism in the catalogue starts legal in both games, or says why not.

**Person:** a student who has never seen the app builds a 2026 robot with an intake, a hopper and a
shooter in five minutes, without help.

## 5. Mechanisms

Each mechanism behaves like the real one, and a closed-form number guards it.

| Mechanism | Should behave like this | Sum |
|---|---|---|
| Elevator | Stages move by the rigging (4.2); gravity acts on every moving stage; the motor drives the spool through its ratio | Holding current at any height within 2 % of `m g r / (kT N η n)` (load, spool radius, torque constant, ratio, efficiency, motor count); full travel within 5 % of the time the motor curve gives |
| Arm, wrist | Gravity torque goes with the cosine of the angle; a wrist rides on its arm | Holding current when level within 2 % of `m g L / (kT N η n)` |
| Telescope | Like an elevator, along the arm; the arm's load grows as it extends | The arm's holding current, extended and retracted, from the parts' moments |
| Intake, claw | Rollers squeeze, grip, pull and slip; in Full the squeeze sets the current | Press force against the elastic-foundation formula (PLAN.md D4, `crates/sim/src/contact.rs`), then against a press test (M8); a piece pulled in without slipping moves at the rollers' surface speed |
| Shooter | The flywheel spins up on its motor curve; the piece leaves at a speed set by surface speed, squeeze and grip | Spin-up time within 5 % of the closed form for the motor and inertia; exit speed against a measured throw (an M1 leftover) |
| Turret | Turns within its range | Time for a half turn, from the motor curve |
| Climber | Lifts the robot when it can, and stalls when it can't | One geared for 1.2 times the robot's weight climbs; one geared for 0.8 times stalls |
| Beam break | Trips when a piece crosses its line; a button can run a motor until it trips | Works today |

*Today:* the gates check a geared lift against an independent Python run, roller intakes, that
results hold as the time step shrinks, slope friction (a block slips at atan μ), the drivetrain and
battery, and scoring on the field. The holding-current and travel-time sums above aren't tests yet. Four-bars, winches and
pneumatics aren't built yet (M2 leftovers).

## 6. Pieces and the field

### 6.1 Pieces

| Piece | Size and mass | How it's modelled | Trust |
|---|---|---|---|
| CORAL (2025) | 11 7/8 in. of 4 in. Schedule 40 foam-core PVC pipe (4.5 in. outside, 4.026 in. inside), 1.1 to 1.8 lb (manual section 5.7); 0.66 kg is used | A rigid tube. In Full it scores only by really landing on a branch or in the trough | Size and mass published; the mass is mid-range |
| ALGAE (2025) | A rubber ball inflated to 16 to 16.5 in.; 16.25 in. is used | An inflated ball: its pressure (0.5, 1 or 1.5 psi) and skin set how it squashes | Size published. Pressure and mass (0.68 kg) estimated: the manual inflates it to size and gives no pressure |
| FUEL (2026) | 5.91 in. foam ball, 0.448 to 0.5 lb; 0.215 kg is used | A foam ball (the foam law) | Size and mass published. Stiffness measured: AndyMark's 2026 testing report, on aged balls |

### 6.2 The field

- **Built from the manual's drawings**, with simple contact shapes and FIRST's own models for looks.
  *Today:* works for REEFSCAPE and REBUILT.
- **A zone counts what the manual counts.**
  - REEFSCAPE's PROCESSOR counts ALGAE that has gone through its 28 by 20 in. opening, which starts
    7 in. off the carpet.
  - REBUILT's HUB counts FUEL that goes through its 41.7 in. hexagon.

  *Today:* works since f48d7b7. Before that, ALGAE counted on the carpet in front of the PROCESSOR,
  and the HUB was a square.

  **Test:** `processor_counts_algae_through_the_opening_only`, `the_hub_counts_fuel_through_its_hexagon`.
- **Everything the manual stages is staged.** *Today:* REEFSCAPE's 12 REEF ALGAE are missing (G20).

### 6.3 Human players

A feeder is a HUMAN PLAYER:

- It hands one piece at a time to a robot that has stopped at it.
- It waits while the robot already holds a piece of that kind, and while the last piece it sent is
  still falling or rolling. A piece that lands on the carpet stays there for the robot to pick up.
- Each station hands out its own stock. REEFSCAPE's 57 to 60 CORAL per alliance are split between
  its two CORAL STATIONS, 29 each.

*Today:* works since f48d7b7. Before that, each station held 2 pieces that came back to it when they
left the field, and handed one out whenever a robot was in reach and its interval had passed. **Test:** `a_coral_station_hands_out_its_own_stock`.

*Not yet* (G21): human players don't score. In REEFSCAPE they score ALGAE in the NET once a robot
passes it to them; in REBUILT they throw FUEL into the HUB from the OUTPOST AREA. Pieces that leave
the field should come back the way the manual says; today they simply leave play.

### 6.4 What a game pack must be able to say

A pack today holds:

- field elements;
- scoring zones (boxes or regular prisms), with seats and exits;
- human players, each with its stock;
- staged pieces;
- the timing and the start;
- the robot's size limits.

At kickoff it will also need these (G19):

| Rule | REEFSCAPE (2025) | REBUILT (2026) |
|---|---|---|
| **Phases** within a period | None, though G428 protects a robot on its CAGE in the last 20 s | TELEOP is a 10 s TRANSITION SHIFT, four 25 s ALLIANCE SHIFTS, then 30 s of END GAME |
| **Scoring windows**: a goal that only sometimes counts | None | Each HUB is active in AUTO, the TRANSITION SHIFT and END GAME. In the SHIFTS the alliances' HUBS take turns, and the alliance that scored more FUEL in AUTO goes inactive first |
| **Robot tasks**: leave, park, climb | LEAVE in AUTO, 3; PARK in the BARGE ZONE, 2; off the ground on a shallow CAGE, 6, or a deep CAGE, 12 | TOWER LEVEL 1: 15 in AUTO (2 robots at most), 10 in TELEOP; LEVEL 2, 20; LEVEL 3, 30 |
| **Piece limits** | One CORAL and one ALGAE at a time (G409) | |
| **Ranking points** | AUTO RP; CORAL RP (7 CORAL on each level, or on 3 levels with the Coopertition bonus: 2 ALGAE in each PROCESSOR); BARGE RP (16 BARGE points) | ENERGIZED (100 FUEL in an active HUB), SUPERCHARGED (360), TRAVERSAL (50 TOWER points) at regional and district events |
| **Scoring delay** | CORAL and ALGAE still count for 3 s after AUTO and after TELEOP; CAGE points are judged 3 s after the end | FUEL still counts for 3 s after AUTO and after TELEOP; TELEOP TOWER points are judged 3 s after the end |

Both games raise some ranking-point thresholds at championships. In 2026, ENERGIZED needs 240 FUEL at
District Championships and 360 at the FIRST Championship, where SUPERCHARGED needs 500. A pack needs
thresholds for each event level.

A sketch of the data, to be settled when it's built:

```json
"phases": [ { "name": "AUTO", "seconds": 20 }, { "name": "TRANSITION SHIFT", "seconds": 10 },
            { "name": "SHIFT 1", "seconds": 25 }, { "name": "END GAME", "seconds": 30 } ],
"zones": [ { "name": "Blue HUB",
             "active": { "always": ["AUTO", "TRANSITION SHIFT", "END GAME"],
                         "taking_turns": ["SHIFT 1", "SHIFT 2", "SHIFT 3", "SHIFT 4"],
                         "first_out": "more AUTO FUEL" } } ],
"tasks": [ { "name": "LEAVE", "at": "end of AUTO", "outside": "Blue starting line", "auto_points": 3 },
           { "name": "Deep CAGE", "at": "end", "climb": "Blue deep CAGE", "points": 12 } ],
"limits": [ { "piece": "coral-2025", "held": 1 }, { "piece": "algae-2025", "held": 1 } ],
"ranking": [ { "name": "BARGE RP", "when": "task points >= 16", "rp": 1 } ]
```

In Concept, a climb is a check and a time. A climber that can reach the bar and lift the robot
climbs, taking as long as its motor needs. Full climbing comes later.

## 7. Playing

### 7.1 Practice

Drive, collect and score with no clock. Human players feed as they would in a match. *Today:* works.

### 7.2 A match

- **The pack's timing and start, and the manual's points by period.** *Today:* works.
- **On screen:** time left, the phase, the score and what's held. *Today:* partly. Phases need G19.
- **Rule warnings as they happen.** Each is logged with its time and shown on the match card:
  - over the extension limit (in REBUILT, also extending past more than one side at once);
  - over a height limit;
  - more pieces than allowed.

  *Today:* not yet (G27). The size checks run only in the archetype drawing.
- **The match card at the buzzer** (section 3, step 6). *Today:* not yet (G22).

### 7.3 The autopilot benchmark

This is the main tool for comparing designs. A person's driving varies by seconds per cycle, which
is more than most design changes. Without a benchmark, comparing two archetypes compares two
drivers.

- The pack names its standard cycles, from a human player or an area of the field to a scoring
  zone. Examples: "CORAL STATION to L4", "ground FUEL to the HUB".
- An autopilot drives each cycle ten times or more, and drives every robot the same way:
  - as fast as the drivetrain allows;
  - lined up square before it scores;
  - with a fixed pause for the operator.
- It reports each cycle's median and spread, how often it succeeded, and points per minute.
- The results sit side by side for variants (section 11).

**Test:** the same robot and seed give the same numbers twice.

*Today:* not yet (G23). The scripted driver exists only in the tests (`Driver`, `go` and `around` in
`crates/sim/tests/gates.rs`). Its station-to-L4 cycles with the elevator starter take 9.2, 11.8 and
16.0 s.

### 7.4 What a match is worth

A kickoff decision needs points per match for a strategy, with a spread. It adds up the AUTO plan,
the TELEOP cycles at the benchmark's rate times their points, and the endgame task, less the time
spent waiting at stations. *Today:* not yet. It needs G19 and G23.

### 7.5 Six robots (M7)

Partners and opponents run in Concept on the same autopilot, with traffic at the stations and
defence. *Today:* one robot per world (G25). Concept must run six robots at real time or better
(section 14).

## 8. Driving

- **Field-relative by default on the field**, with a slow mode and assists: LB or RB lines up on a
  REEF branch. *Today:* works.
- **Two gamepads, like a drive team.** The first drives; the second runs the operator's buttons.
  *Today:* every gamepad drives the same robot, and their sticks add up (G26).
- **Shortcuts never reach the robot.** Ctrl plus a key (Cmd on a Mac) is a shortcut, never a drive
  key. *Today:* works. On a Mac, Cmd+S drove the robot backward until cff16b7.
- **The camera follows the robot on the field, and "Frame robot" finds it wherever it is.**
  *Today:* works. Until df0524c, "Frame robot" aimed at the middle of the floor, and one trackpad
  swipe sent the zoom to its limit.

## 9. The numbers, and how far to trust them

### 9.1 Four levels of trust

| Level | Means | Example |
|---|---|---|
| **Measured** | Measured by the team, on their own parts | A press test on a wheel; a weighed mechanism |
| **Published** | From a datasheet, a vendor's ratio or the game manual | Kraken X44 curve; MK5n steering 287:11; CORAL 1.1 to 1.8 lb |
| **Estimated** | Worked out by a model from published facts | Wheel stiffness from durometer and how the wheel is built; battery resistance |
| **Guessed** | A stand-in the app picked | The importer's motor guesses, named "(guessed: check it)" until checked |

### 9.2 Inputs

| Input | Value | Source | Trust |
|---|---|---|---|
| Motor curves (Kraken X60, X44, NEO, ...) | Free speed, stall torque, stall and free current | Vendors (the Kraken X44 figures follow WCP's table since f48d7b7) | Published. The X60's published torque constant is 1.4 % above 1/kV, so the battery always supplies at least the work done plus the copper's heat |
| Swerve modules | Drive and steering ratios, wheel | Vendors (MK5n steering, X2i drive and the MAXSwerve wheel were corrected in f48d7b7) | Published |
| Wheel stiffness | From durometer and how the wheel is built (solid, spoked, flex) | `docs/BENCH.md` | Estimated until a press test (M8) |
| Tread friction | Per tread and surface | The library | Estimated |
| Carpet friction | 1.0 | The game pack | Estimated |
| CORAL, ALGAE, FUEL | See 6.1 | 2025 and 2026 manuals; AndyMark for FUEL | See 6.1 |
| Battery | 12.8 V open circuit; 12 mΩ inside it and 8 mΩ in the wiring; 6 A for the controller, radio and lights | Typical values | Estimated |
| Brownout | Below 6.75 V | roboRIO | Published for the roboRIO; 2027's Systemcore value isn't published yet (G36) |
| Main breaker | 120 A, heating with the square of its current | Rating published | The trip curve is estimated |

### 9.3 Outputs

| Result | Good for | Not good for |
|---|---|---|
| Cycle time (Concept) | Ranking archetypes on one script | Promising what a real driver will do |
| Current and squeeze (Full) | Ranking wheels and squeezes on one intake | Quoting amps before a press test |
| Tip margin | Comparing designs; as good as the masses | |
| Energy, lowest voltage | Comparing designs and strategies | Absolute volts before the battery is measured |

The rule is that a result shows its trust level next to the number.

## 10. The battery and motors over a match

- **The battery tires.** Its open-circuit voltage falls with the charge used, and its resistance
  rises as it empties, following a published or measured discharge curve. *Today:* 12.8 V and 12 mΩ
  from start to finish (G11).
- **Motors heat.** Each motor's winding and case warm with its current and cool to the air, using
  published thermal data where it exists. A controller that protects a hot motor cuts its output, as
  real ones do. Elevators, climbers and stalled intakes fail this way in eliminations. *Today:* not
  modelled (G12).
- **The main breaker** heats and, if set to, trips. *Today:* works.
- **A brownout** turns every output off, and the wheels coast. *Today:* works.

**Sum:** a stalled motor at a set current reaches its thermal limit within 25 % of the time the
vendor gives, or the time the team measures.

## 11. Compare and decide

- **Variants in one step.** Duplicate the robot, change one thing, and run both on the same script
  and seeds. A table shows each result, the difference, and whether the difference is bigger than
  the run-to-run spread. If it isn't, it says "no clear difference". *Today:* not yet (G24).
  Analyze compares recorded runs.
- **Sweeps.** Vary up to three things at once and get a heat map and a CSV. *Today:* works. Until
  4441a0e, starting a new sweep could crash the heat map.

## 12. CAD import

- **The first import sets the robot's frame, and a re-import keeps it.** *Today:* works since
  cff16b7. Before that, a re-import centred the new CAD on its own bounding box, so adding a
  mechanism shifted every part off its joints and rollers.
- **An import goes to a staging folder.** The project's CAD changes only when you accept it, and an
  import started in one project can't be applied to another. *Today:* no (G28). An import writes
  over the project's CAD before you've reviewed it.
- **Repeated parts each map to their own copy.** *Today:* not always (G29). Copies matched by their
  loose names (without Onshape's <1>, <2>) each count from the first copy, so several can land on
  it. When there are more copies than parts, the extras land on the last one.
- **Onshape keys.** The screen says where they came from (environment variables or the saved file),
  and they can be forgotten at once. *Today:* works since cff16b7.
- **The Onshape budget** (about 2,500 calls a year) is counted. Tests never spend it, and nothing
  polls faster than every 30 s. *Today:* works.

## 13. Robot code (M9)

The goal is for the team's own robot program to drive the simulated robot. Software students can
then test autonomous routines and subsystems before the robot exists.

- **WPILib simulation.** The program runs on the laptop in WPILib's simulation. WPILib's WebSocket
  extension (HALSim) carries its motor outputs and sensor readings to and from the simulator.
- **Phoenix 6 devices first.** 8793's code uses CTRE's Phoenix 6 swerve library (TalonFX, CANcoder,
  Pigeon 2). These devices are fed through Phoenix 6's simulation state: the simulator sets each
  one's supply voltage, rotor position and velocity. REV devices come after.
- **Lock-step timing.** The simulator and the program take turns every 20 ms, so a slow laptop
  doesn't change the result.

**Test:** the team's 2025 swerve code drives a matching simulated drivetrain. Its odometry stays
within 2 % of the simulator's own position over a 10 m path, and an autonomous routine runs to its
end.

The 2027 control system (Systemcore and WPILib 2027) is still changing, so this comes last.

## 14. Quality bars

| Bar | Target | Today (4-core Linux; a robot with an elevator, claw and intake) |
|---|---|---|
| One robot, full field, Full physics | Real time or faster | REEFSCAPE 10.0×, REBUILT 4.0× |
| One robot, Concept | 6× or faster, so six robots run at real time | REEFSCAPE 39.9×; REBUILT 2.9× (G18) |
| Loading a field | Under 0.5 s | REEFSCAPE 0.04 s, with 116 CORAL in the stations' stock; REBUILT 0.10 s |
| Rebuilding a mechanism | Under 1 ms, so a drag stays smooth | 0.3 ms |
| Drawing | 60 frames a second with the field showing, on a team laptop | Needs a person and a GPU |
| Tests | Every crate's tests in CI on Linux, macOS and Windows | Works since f31308c |
| Failures | Nothing hangs or fails silently | Background jobs report failures since 4441a0e. A panic on the simulation thread still freezes the view with no message (G32) |

## 15. Gaps

Sizes: S is under a day, M is a day or two, L is longer. The physics findings G13 to G17 come from
the December 2026 review.

| # | Area | Gap | Why it matters | Size |
|---|---|---|---|---|
| G1 | Starters | "Elevator, claw and ground intake" starts with its intake 17.1 in. and its claw 7.0 in. outside the ROBOT PERIMETER (R102 allows only bumpers) | The first robot a student opens reads "Over limit" | M |
| G2 | Templates | The intake's "Pivots out" folds to 100° about a pivot over the bumper, and still sits 8.1 in. out | No intake template can start legally | M |
| G4 | Templates | The elevator's rigging setting is ignored | Wrong speeds and motor load for continuous elevators | M |
| G5 | Templates | Template wheel sizes come from the built-in library only | A custom wheel is drawn and simulated 2 in. across | S |
| G6 | Templates | The shooter's hood sits 3 cm off | Wrong exit angle, and the drawing is off | S |
| G7 | Templates | A rebuild finds the student's edits by rebuilding the template with today's code. After an update changes a template, its old output can be taken for edits and kept | A template fix in an update may not reach old projects | S |
| G9 | Drivetrain | Each wheel's grip is an equal share of the weight | Top-heavy robots accelerate and brake too well | M |
| G10 | Drivetrain | The drivetrain works out wheel forces in the horizontal plane, with the full weight on the wheels, even on a slope | Speed and traction over REBUILT's BUMPs are only rough | M |
| G11 | Electrical | Battery voltage and resistance don't change during a match | Late-match brownouts are missed | S |
| G12 | Electrical | No motor or controller heat | Mechanisms that overheat in eliminations look fine | M |
| G13 | Controls | "Gains from the model" takes the gravity term (kG) from the size of the gravity load, not its sign, and assumes an arm is level at zero. An arm that starts upright gets kG = 0, and the climber and imported arms can get the wrong sign. It also works at the starting pose, not the pose now as the button says | The suggested feed-forward can double the gravity load instead of cancelling it | S |
| G14 | Contact | A soft piece pressed where two collision hulls meet feels each hull's full force. The importer cuts plates into neighbouring slabs, so seams are common | Up to twice the squeeze near a seam, plus a sideways push | M |
| G15 | Drivetrain | Rolling drag widens each wheel's force limits, and is never applied as a force | The robot never coasts down, and about 80 W of loss at full speed is missing from match energy | S |
| G16 | Contact | The hysteresis in the roller and soft-piece contacts acts as a damper, which the time step only keeps stable up to a force: about 107 N on FUEL at 1 ms (72 N in Concept's 2 ms), 430 N on CORAL | Past that, the squeeze chatters by about 20 % and peak squeeze reads high | M |
| G17 | Concept | A held piece adds its weight, but no inertia, and isn't in the drivetrain's mass or the centre of mass | The tip margin is optimistic with a piece held high | S |
| G18 | Speed | REBUILT in Concept runs at 2.9×, slower than Full: MuJoCo solves about 200 contacts as the robot ploughs through FUEL | Six robots on REBUILT can't run in real time | M |
| G19 | Game packs | Packs can't say phases, scoring windows, robot tasks (LEAVE, BARGE, TOWER), piece limits, ranking points or a scoring delay (6.4) | Match scores leave out whole parts of the game | L |
| G20 | REEFSCAPE | The 12 REEF ALGAE aren't staged | ALGAE cycles off the REEF can't be practised | S |
| G21 | Human players | Human players don't score (REEFSCAPE's NET; REBUILT's HUB, from the OUTPOST AREA), and pieces that leave the field leave play | Points and pieces are missing | M |
| G22 | Matches | No match card at the buzzer | A match's lessons scroll away | M |
| G23 | Matches | No autopilot benchmark | Comparing designs compares drivers | L |
| G24 | Compare | No variants with run-to-run spread | Small differences look real | M |
| G25 | Matches | One robot per world (M7) | No partners, opponents or traffic | L |
| G26 | Driving | Every gamepad drives the same robot | No driver and operator split | S |
| G27 | Matches | No rule warnings during a match (extension, height, piece count) | A design that only breaks the rules while moving passes | M |
| G28 | CAD | An import writes over the project's CAD before it's accepted, and import state carries across projects | Cancelling a re-import still leaves the new CAD under the old rig | M |
| G29 | CAD | Copies of a repeated part matched by their loose names can all land on the first copy, and extra copies on the last | A copy (a wheel, a bearing) can sit in the wrong link and move with the wrong mechanism, while another is left out | M |
| G30 | Undo | Build and Bench edits never close their undo step, so a morning of changes undoes as one. A drag in the archetype builder adds about 60 steps a second, pushing older history past the 300-step limit | Undo takes back too much, or too little | S |
| G31 | Speed | Analyze copies the whole recording every frame while holding the simulation's lock | Analyze stutters and the simulation stalls | M |
| G32 | Failures | A panic on the simulation thread freezes the view with no message | It looks like a hang | S |
| G33 | Number fields | A number that doesn't parse snaps back with no message; Esc commits instead of cancelling | Typing feels broken | S |
| G34 | View | "Hide the collision boxes" waits for something else to rebuild the view | The checkbox seems not to work | S |
| G36 | 2027 | Systemcore's brownout voltage isn't published yet | 2027 brownout timing is a guess | S, once published |
| G37 | Speed | The window redraws at full rate even when paused and idle | It drains a laptop's battery in the pits | S |

## 16. Build order

Kickoff is early January 2027, so put what kickoff weekend needs first.

**Before kickoff:**

1. G19, as much as the 2027 game needs: phases, scoring windows and robot tasks.
2. G1 and G2: an intake template that pivots from inside the perimeter, and legal starters.
3. G22: the match card.
4. ~~G3 and G8: realistic starter weights and the weigh-in weight.~~ Done.
5. ~~G35: CI runs the app's tests.~~ Done.

**Weeks 1 to 3 of the build season:**

1. G23 and G24: the autopilot benchmark and variants, so designs can be compared without driver
   noise.
2. G28 and G29: staged imports and repeated parts, before teams import their CAD.
3. G11 and G12: the battery and motor heat, for sizing mechanisms.
4. G9 and G13 to G17: the physics findings.
5. G4 to G6, G26, G27 and G30 to G34: smaller template, driving and app fixes.

**After that:**

1. M7: six robots (G25), with G18 first.
2. M8: press tests.
3. M9: robot code.
4. G10 (terrain), G20, G21, G7, G37, and G36 once it's published.

## 17. Sources

- 2025 game manual, V13: [2025GameManual.pdf](https://firstfrc.blob.core.windows.net/frc2025/Manual/2025GameManual.pdf).
  Used: R102 to R105 and R408 (size and weight), G409 (pieces held), G428 (CAGE protection), section 5.7
  (CORAL), Table 6-2 (points and ranking points), and section 6's 3 s scoring rules.
- 2026 game manual, TU22: [2026GameManual.pdf](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf).
  Used: Tables 6-2 to 6-5 (shifts, HUB status, points, ranking thresholds), section 6.5's 3 s
  scoring rules, and the HUB and FUEL dimensions.
- MK, [ES17-12 battery datasheet](https://revrobotics.com/content/docs/ES17-12_User_Guide.pdf): 6.0 kg.
  Other copies of the sheet say 5.9 and 6.3 kg.
- WCP, [Kraken X44 motor performance](https://docs.wcproducts.com/welcome/electronics/kraken-x44/kraken-x44-motor/overview-and-features/motor-performance).
- YAGSL, [standard conversion factors](https://yagsl.yassrobotics.com/reference/standard-conversion-factors.md)
  (swerve module ratios).
- REV, [MAXSwerve module](https://revrobotics.com/rev-21-3005) and
  [MAXSwerve wheel](https://www.revrobotics.com/rev-21-3004/).
- WPILib's 2025 field layout, for the AprilTags that place the CORAL STATIONS (tags 1, 2, 12 and 13)
  and the PROCESSORS (3 and 16).
