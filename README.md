# FRC Prototype Simulator

A design tool for FRC robots. Build a robot from blocks or bring it in from CAD, then see whether
it picks the game piece up, how fast it cycles, what it draws from the battery, and whether it tips.
Compare wheels on an intake before you cut anything.

## Install

### Windows

1. Go to the [latest release](https://github.com/TylerHandel/FRC-Prototype-Simulator/releases/latest).
2. Download `FrcPrototypeSim-win-Setup.exe` and run it.
3. That's all. The app keeps itself up to date: when a new version is out it downloads it in the
   background and restarts into it when your work is saved (or when you close it).

### Mac preview

Open the [Mac preview builds](https://github.com/TylerHandel/FRC-Prototype-Simulator/actions/workflows/macos-preview.yml), select a successful run, and download the artifact for your Mac. Choose **arm64** for Apple Silicon (M-series) or **x86_64** for Intel. GitHub requires sign-in for artifact downloads.

Unzip the download and the simulator ZIP inside it. Drag **FRC Prototype Simulator.app** into **Applications**. The preview includes its physics library and CAD reader. To update, download the next preview and replace the app.

The preview uses an ad-hoc signature. If macOS blocks the first launch, follow [Apple's instructions for opening a trusted app](https://support.apple.com/en-us/102445).

## Your first ten minutes

On **Home**, type a name, pick the game and press **Start with a drivetrain**. Or open an example to look around one that already works.

You're in **Build**, which has three steps across the top.

### 1. Design

Your robot is on the left, with three ways to add to it. Use whichever you like, and mix them.

- **Jobs** is the easiest. It lists what the game asks of a robot, like "Score CORAL on L4" or "Pick FUEL up off the carpet". A green tick means yours can do it. Click one to see ways to do it. The drawing shows each on your robot in blue as you point at it. **Add this** adds it, sized for that piece and that goal, with its positions and buttons set. **Why these numbers** gives the reasons.
- **Mechanisms** is the catalogue: intakes, claws, elevators, arms, four-bars, wrists, telescopes, turrets, hoppers, indexers, shooters and climbers. Click one to add it, or drag it onto the drawing.
- **Parts** is for your own ideas: panels, tubes, rollers and pivots. Press **Draw panels** and drag a line for each one. From **Side** a line is a floor or a ramp. From **Top** it's a wall that stands up. Ends snap to other panels, the frame and the bumpers. Hold Alt to draw freely, and press Esc to stop.

Click anything to change it on the right. The few numbers that matter most come first, and the rest are under **All settings**. In the drawing, drag a part to move it and drag the gold dot to resize it.

- **Find the best on the Bench** tries soft wheels and squeezes on your intake or claw in full physics, and offers the ones that took every piece.
- **Hands pieces to** sets where a piece goes next, like intake to hopper to shooter.
- **Split into parts** turns a hopper, claw, indexer or intake into the panels, rollers and pivot it's made of, so you can change each one.

Above the drawing, **Size**, **Weight** and what's missing turn red or yellow when something's wrong. Click one for details. **Show** draws the robot in its starting position or at any saved one. **3D** runs it live.

### 2. Controls

Each saved position has a button. Drag a blue handle to teach a position, or type its height or angle. **+ New position** makes another. To run rollers with a position, select the roller under **Mechanism actions** and pick the same gamepad button, marked **share with**. Check **Use as starting position** on the one the robot starts matches in.

### 3. Drive

Drive with W A S D and the arrow keys, or a gamepad. The panel on the right lists your buttons. **Place in front of robot** puts a piece down to pick up. On the REEFSCAPE field, hold **LB** or **RB** (keyboard **[** or **]**) to line up with a branch, at the **Bumper clearance** you set for that position in Controls.

### The other tabs

- **CAD**: bring your robot in from Onshape or a STEP file.
- **Bench**: the intake on a stand with a piece driven onto it. Pick wheels to compare under
  "Compare wheels" and press **Run the comparison**: each wheel's current, squeeze and speed,
  side by side.
- **Field**: press **Start a match**. The cycle log shows your cycle times, and a match card at the
  buzzer shows your points.
- **Analyze**: plots of the run, the power budget, and a CSV export.

The **Field** has REEFSCAPE (2025) and REBUILT (2026). At kickoff, add the new game yourself, with
no programming: [docs/KICKOFF.md](docs/KICKOFF.md) takes you through it step by step. Its jobs show
up in Build by themselves.

For a CORAL held upright, select a claw and press **Set up for upright CORAL**. The **Upright CORAL
scorer** example has a complete L4 setup: in Drive, hold the intake and press **Feed into claw**, let
go, choose **Clear L4**, line up, choose **Seat L4**, then reverse the rollers and back away.

Both built-in fields use FIRST's competition STEP assemblies for the visual model and simpler
surfaces for contact. [Official field assets](https://www.firstinspires.org/resources/library/frc/archived-games)

Every number field takes units and sums: `1.75in`, `30mm`, `2ft + 3in`, `30/11`.
Ctrl+Z undoes anything. Ctrl+K finds any action by name. Projects save themselves.

## Bring in your CAD

Open the **CAD** tab, then paste your Onshape assembly's link. Full directions, including getting your API
keys: [docs/IMPORTING.md](docs/IMPORTING.md).

## Two levels of physics

- **Concept**: for the first week. A mechanism picks a piece up when the piece is in its pickup
  zone with its rollers running. Joints, motors and the battery are fully simulated.
- **Full**: for design review. Rollers really squeeze, grip and slip on the piece; the squeeze
  sets the current. Pieces bump into the robot's real parts from the CAD, ALGAE squashes like a
  ball, and a CORAL only scores if it really lands on a branch. Each mechanism has its own
  setting.

Add a **beam break** to any link (click it, then "Add a beam break"), and set a button to run a
motor "until" it trips, the way an intake stops when it has a piece.

In **Layout**, select an intake, roller claw, or shooter and open **Wheel profile and grip**. Click the side profile to cut a full-width V notch, then set its depth, width, angle, and repeat count. The cuts apply to the selected mechanism's wheels. The **Piece fit** readout checks whether a sideways-fed CORAL can seat behind the claw's roller axles.

The 2-, 3-, and 4-inch AndyMark compliant wheels and the 3- and 5-inch AndyMark Compliant Stars use center sections sampled every two degrees from the manufacturer's 1/2-inch hex STEP files. A plane-stress elastic solve on those sections estimates directional stiffness with the shaft constrained. Wheel hardness scales the estimated tread modulus. The realtime solver uses that stiffness in its roller contact model. Through-width extrusion, large pocket collapse, the stiffness of edited cuts, and dry tread friction are approximations. **Use a measured press force** calibrates one wheel against a flat plate at the indicated compression. **Tune CORAL friction** accepts static and sliding coefficients for the selected mechanism. [AndyMark wheel CAD](https://andymark.com/products/compliant-wheels), [AndyMark star CAD](https://andymark.com/products/compliant-stars).

## For developers

[docs/DEVELOPING.md](docs/DEVELOPING.md): building, testing, releasing. [PLAN.md](PLAN.md): the
design, what was measured, and what's left.
