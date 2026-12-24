<p><picture><source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-dark.png"><img src="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-light.png" width="64" alt=""></picture></p>

# Robot Process Studio

![Version](https://img.shields.io/badge/version-0.1.0-0275fa)
![ROS 2](https://img.shields.io/badge/ROS%202-Lyrical-22314E)
![Source](https://img.shields.io/badge/source-private%2C%20on%20request-lightgrey)

**From a CAD file to a shift of finished parts.** By
[Aakash Luharpanchal](https://github.com/Aakashluharpanchal), robotics engineer.

Robot Process Studio is software for robotic surface finishing and
assembly: polishing, sanding, deburring, drilling, pick-and-place and more.
It plans the robot's paths straight from CAD, works out where the robot and
the part should stand, proves every job in a physics simulation, and runs
it on the arm. In **Dark Factory mode** it runs whole lines of robots,
part after part, with nobody standing at the cell. An operator panel, laid
out like a machine-tool control, runs on the shop-floor PC and on any phone.

> This repository is the public showcase. The source code is private.
> Employers and partners can ask to see it: see [Source code](#source-code).

![Seven simulated robots on three lines make one product: one robot holds a housing while another drills it, a cover is polished, sealant goes on, the robots hand parts to each other](docs/images/line-demo.gif)

<sub>23 s from the assembly demo: a simulation at ten times speed. No real robots or parts are in it.</sub>

| | |
|---|---|
| **What it is** | One desktop program (Process Studio) and an operator panel (the HMI), built on ROS 2 |
| **Who it is for** | Manufacturers with finishing and assembly work that is hard to staff, and the integrators who build their cells |
| **What it replaces** | Teaching robot points by hand, trial-and-error cell layouts, and a PLC program written for every cell |
| **Robots** | Universal Robots today; FANUC and ABB for planning and layout, execution next |
| **AI** | Any AI model plugs in as one block of a workflow; image detection on the line and learning from the plant are planned |
| **Where it stands** | Version 0.1.0. Runs end to end in simulation, up to seven robots on three lines making one product. Tested on the real robot's driver with mock hardware; first runs on a physical arm are next |

## Contents

- [Engineering highlights](#engineering-highlights)
- [The problem](#the-problem)
- [How it works](#how-it-works)
- [Process Studio](#process-studio)
- [Dark Factory: from one cell to a factory](#dark-factory-from-one-cell-to-a-factory)
- [Operator HMI and digital twin](#operator-hmi-and-digital-twin)
- [AI in the cell](#ai-in-the-cell)
- [Built for a real plant](#built-for-a-real-plant)
- [Architecture](#architecture)
- [Where it stands, and what is next](#where-it-stands-and-what-is-next)
- [Testing and quality](#testing-and-quality)
- [Safety](#safety)
- [Open-source parts](#open-source-parts)
- [Source code](#source-code)
- [Licence](#licence)

## Engineering highlights

What was hard, and how it was solved.

- **Placement search on the GPU.** Where the part and the robot should stand is searched over every point, all eight arm postures and every collision. CUDA kernels through CuPy score many poses at once, one GPU thread per candidate: a plate takes **4.9 s on a laptop RTX 3050 instead of 101 s on six CPU workers**, with the same answer, checked point by point.
- **Closed-form inverse kinematics in C++.** A spherical-wrist solver for FANUC and ABB arms and the UR solver with settable (calibrated) DH values, behind pybind11. A target pose in, every valid joint solution out, with numeric IK as the fallback. Open source: [analytic-ik](https://github.com/Aakashluharpanchal/analytic-ik).
- **Several robots on one part.** Seven robots on three lines in one Gazebo simulation, with hand-overs, tool changes and one robot holding a part while two others polish it. The line check measures the polishing pad's stand-off on the held part (within 0.25 mm) and that nothing slips in a hand-over.
- **Found by measuring.** Each robot program listened to every TF frame of the whole line, using a quarter of a core each. Computing poses from the URDF and the robot's own joints gave the same answer to 0.00001 mm at about 7 % CPU. A crash at shutdown under secure DDS was traced through a core dump to an action client that was never destroyed. The forward kinematics is open source: [urdf-fk](https://github.com/Aakashluharpanchal/urdf-fk).
- **CAD to robot paths.** STEP AP242 and meshes come in, are meshed with gmsh, and become tool-aware paths on any surface, with tool frames, stand-off and keep-out masks.
- **Built like a product.** Secure ROS 2 (SROS2), operator roles, a TLS gateway to MQTT and OPC UA, and a web HMI with its own WebGL digital twin. **1,200+ unit tests** and **31 end-to-end checks** drive the real program and simulation headless, kept apart from a running cell by their own ROS domain and Gazebo partition. CI runs on every push. ([tests](#testing-and-quality))

## The problem

Finishing is one of the last manual steps in many factories. The work is
dusty, repetitive, hard on the body and hard to staff. Robots can hold a
polishing spindle well. What stops most plants from using them is
everything around the robot:

- **Programming.** Every new part needs a new robot program: points taught
  on a pendant, or an offline-programming specialist. In high-mix,
  low-volume work, the programming cost eats the labour saving.
- **The cell layout.** Whether the arm reaches the whole surface at a
  comfortable posture depends on where the part and the robot stand. This
  is usually found by trial and error on the shop floor.
- **Running unattended.** A robot program finishes one part. A shift needs
  parts fed in and taken away, worn pads changed, bad parts rejected, and a
  plan for every way it can stop. Today that logic sits in a PLC written
  for each cell, or a person stands next to the robot.

Robot Process Studio covers all three in one program. The person using it
needs to know the process, not robot programming.

## How it works

```mermaid
flowchart LR
    A[CAD file<br/>STEP, IGES, STL ...] --> B[Surfaces and<br/>toolpaths]
    B --> C[Cell layout<br/>and reach]
    C --> D[Simulation<br/>physics + planning]
    D --> E[Real robot]
    E --> F[Unattended shift<br/>queue, stations, recovery]
    F -. measured results .-> B
```

| Step | What happens | Why it matters |
|---|---|---|
| **Part** | Import CAD (STEP AP242, IGES, BREP, STL, OBJ, PLY, glTF ...) at any scale; click the faces to finish and the edges to follow; measure it; cut it open with a section view. | Supplier CAD is healed and sewn on import, so faces and edges can be picked even on messy files. |
| **Processes** | Polishing, sanding, deburring, drilling, sealing, screw driving, pick-and-place, scanning, each with its own tool, pattern (cross-hatch, raster, spiral, edge-following ...), spacing, stand-off and speeds. | Patterns are laid on the real curved surface, not a flat projection: domes, cylinders, cones and free-form shapes. |
| **Setup** | Place the robot and the part (X Y Z W P R). Every surface point is coloured by how comfortably the arm reaches it. **Best placement**, **Minimal motion** and **Fewest setups** search for a better layout. | Reach is computed in closed form (C++), and on the GPU if there is one, so thousands of poses are scored in seconds. Layout problems show up before anything is bolted down. |
| **Workflow** | Wire steps into a sequence on a node canvas, with branches and loops: pick, scan, detect, inspect, place, or polish, measure and correct until the part is in spec. | A cell runs multi-step jobs and closed loops, not only single toolpaths. |
| **Simulation** | One click starts the whole cell: physics (Gazebo), motion planning (MoveIt) and a 3D view of the robot's path. | Every job runs on a virtual robot before the real one moves. |
| **Real robot** | Universal Robots arms, through the maker's own driver. Studio asks before the first real move and enforces a speed limit. | The same job file runs in simulation and on the arm. |
| **Dark Factory** | Lines of robots run a production queue unattended: load, work, hand over, inspect, unload, with stations and recovery rules. | A robot program becomes a production shift. |

## Process Studio

One window with a tab for each step: **Machine, Part, Setup, Mapping,
Operation, Simulation, View**. Simple by default; expert settings sit
behind **Advanced**.

![Process Studio: a CAD lens with its cross-hatch polishing toolpath](docs/images/polish-studio.png)

**Cell layout and reach.** The robot, fixture and part are shown as one
assembly, every surface point coloured by how comfortably the arm reaches
it. The placement searches try every arm posture for every point and
confirm the winner in MoveIt against the full robot meshes. On an NVIDIA
card they run on the GPU (Best placement on a plate: 4.9 s instead of
101 s on a laptop RTX 3050).

![The Setup tab: reach colours and the Position panel](docs/images/studio-setup.png)

**Workflows.** Solid wires set the order. Dashed wires carry data, such as
a detected pose, a scan or a pass/fail result, from one step to the next.
A ready-made sample runs the closed loop of a part: polish, measure,
correct only where it is out, until it is in spec.

![A pick, scan, detect, inspect and place workflow after a dry run](docs/images/studio-workflow.png)

**Measure.** Distances, angles, diameters and the part's mass, picked
straight from the model.

![Measuring from a hole's centre to a corner](docs/images/studio-measure.png)

## Dark Factory: from one cell to a factory

Most robot software stops at "the program runs". A plant needs to know how
many good parts a line turns out in a shift, where the bottleneck is,
whether the robots get in each other's way, and when a person has to step
in. Dark Factory mode answers these before anything is bolted down, then
runs the shift.

**Factory Setup: the floor.** Every robot cell stands on one floor in 3D,
each made from a saved job: its robot (UR, FANUC or ABB, chosen per cell),
table, fixture and part. Feeders, conveyors, hand-over stations, gauges,
tool stations, reject bins and safety fences stand around them.

![Factory Setup: a caged line of three UR robots with feeder, hand-overs and conveyor, the shift playing](docs/images/studio-factory-setup.png)

- **Reach and work zones** for every cell; overlapping zones and stations
  no robot can reach are flagged.
- **Play shift** shows the robots working together; **Check collisions**
  plays the first hour quickly and says when two robots come too close.

**Factory Workflow: the flow.** How parts move through the factory, wired
on the same canvas as a workflow: load, work on a cell or on any free cell,
buffers between cells, inspect (good parts on, others back for rework or
to the reject bin), unload.

![Factory Workflow: load, polish, inspect and unload in a line of three cells, simulated, the bottleneck marked](docs/images/studio-factory-workflow.png)

- **Simulate** gives good parts per hour and each cell's busy, blocked and
  idle share, and marks the bottleneck.
- **Recovery rules** for every way a shift can stop (a job out of reach, a
  failed inspection, a worn pad, a robot alarm, an empty feeder, a full
  output): skip the part, run it again, change the pad, park and call
  someone, or stop.
- **Robots that share a part.** A whole line runs in one simulation: one
  robot takes the part off a conveyor and holds it while the others work
  on it. **Best placement** finds where it is held for each of them.
- **Lines that make one product.** Several lines run at once and wait for
  each other: robots change tools, hand parts over, fit them together and
  measure them. The sample has **seven robots on three lines making a
  sealed bearing unit in 11 operations**, with nothing pressed after
  **Start shift**.

![Seven simulated robots on three lines: machining, polishing, assembly](docs/images/factory-simulation.png)

- **Shift board** on a second screen or, by QR code, on any phone: units
  made, time per unit, which robot sets the pace. Every shift writes a
  report.

![The shift board during a simulated shift](docs/images/shift-board.png)

## Operator HMI and digital twin

A shop-floor panel laid out like a machine-tool control: CYCLE START,
FEED HOLD, feed override, user frames (UF), tool frames (TF), the program,
alarms. It is a web page served by the cell, so it runs on the PC and on
any phone with nothing to install. Closing the page never stops the robot.

- **One cell or a whole line, in the same panel.** Pick a robot (R1, R2 ...)
  and every screen shows it as its own controller would: position, its
  program and the block it is at, its user and tool frames, its tool
  changer, its alarms and its tool path. **LINE** shows every robot at once.
- **SHIFT** gives the exact figures: good units, rejected, reworked, good
  first time, units an hour, when the shift is expected to end, each
  robot's time working, holding, waiting and stopped, and the last checks
  with their values and limits. **MAP** shows the line from above in each
  robot's state; **REPORT** saves the shift as a spreadsheet file.
- **OFFSET** shows how worn each tool is and when it needs changing;
  **PROG** shows each robot's cycle time over its last 20 parts.
- **Alarms** name the robot on every screen, sound, and make a phone vibrate.
- **Digital twin:** GRAPH › TWIN shows the whole simulation, live and in 3D,
  on the PC and on a phone.
- **Phones:** pair with a QR code on the cell's network. From away, over an
  encrypted link, a phone can only watch and press FEED HOLD.

| | |
|---|---|
| ![HMI position screen](docs/images/hmi-position.png) | ![HMI program screen](docs/images/hmi-program.png) |
| ![HMI: every robot of a line, where it is](docs/images/hmi-line.png) | ![HMI: the shift, in exact figures](docs/images/hmi-shift.png) |

![The HMI on a phone: progress, path and position](docs/images/hmi-phone.png)

## AI in the cell

The cell is built so that **any AI model can be plugged in** and used as
one step of a workflow, behind the same safety rules as everything else.
The software does not depend on one AI supplier or one kind of model.

**In the software today:**

- **Any model, one block.** The *AI model* block shows a model a picture or
  a value and asks it a question: yes or no, one of a list, a number, or
  words. Behind it can be a trained vision file (ONNX), a language model
  server on the cell's own computer or network (llama.cpp, Ollama,
  LM Studio, vLLM), or Claude in the cloud. Models are added and tried in
  Setup › AI models; anything that would leave the computer is asked about
  first.
- **Safe by design.** The block has two ways out, *Answered* and *Not
  sure*. A model that is less sure than asked, too slow, crashes or stays
  silent never counts as a pass. On a real robot an AI answer only advises
  for now, and simulated values can never reach the real robot.
- **Pictures kept with every run.** The *Take picture* block takes one
  from the cell's cameras and keeps it with the run, so every AI answer can
  be looked at again.
- **An assistant that understands each run.** A language model reads each
  workflow run when it ends and says in plain words what happened, what
  went right and what to check.
- **Machine-learning foundations.** `process_models` keeps a register of
  learnt models, runs a new model silently beside the old one (shadow
  mode), sets how much each model may decide on its own (autonomy levels)
  and watches for drift. `process_data` keeps the event log and each
  part's history as datasets to learn from.

**Planned, not built yet:**

1. **AI in every shift:** Dark Factory cells and the HMI run workflows with
   the AI block in them, through the same safety gates.
2. **Image detection on the line:** cameras and vision models that check
   each part (or weld) automatically and say whether something is right or
   wrong, with the picture.
3. **One list for one person:** every part the AI is not sure of, from any
   cell, on one screen or a phone, with the picture, what the AI says, and
   Pass, Redo or Reject.
4. **Models that learn from the plant:** those Pass, Redo and Reject
   answers become the right answers models are measured and retrained on;
   a new model runs silently beside the old one until it is proven better,
   and a person switches it on.
5. **Process improvement:** results kept with the process settings that
   made them, so the software can suggest one change at a time, within
   limits, for a person to approve.

## Built for a real plant

| | |
|---|---|
| **Secure ROS** | SROS2: every program of the cell is authenticated and its messages encrypted; others are shut out. |
| **People and roles** | Operators, setters and engineers, each with a PIN. A real run, a restore, a robot connection or a tool-frame change asks for the right role; the run log names who approved it. |
| **Backups** | Machine settings, cell memory and every job in one file; made automatically each day, restorable. |
| **Log and alerts** | One structured log for Studio, the HMI and shifts (90 days); desktop or webhook alerts (Slack, Teams, ntfy) when a shift stops or an alarm is raised. |
| **Simulated is never measured** | Every figure that comes from the simulation says SIMULATED, on every screen and in every report. |
| **One end effector per arm** | Spindle or gripper, never both, enforced by the runtime's safety gates. |
| **Releases and CI** | One version for every package; GitHub Actions builds and tests every push. |

## Architecture

Twenty ROS 2 packages in six layers. Each package uses only its own layer
and those below, and adds what it has (blocks, robots, sensors, processes,
Studio tabs) through contribution points the program finds. New work is a
new module or plugin, not a change to the core.

```mermaid
flowchart TB
    L5["<b>5 Clients</b><br/>Process Studio, Operator HMI, UI themes, cell bring-up"]
    L4["<b>4 Plant</b><br/>Dark Factory engine, shift and cell runners, orders, gateway"]
    L3["<b>3 Data and AI</b><br/>event log, part genealogy, learnt models, AI block"]
    L2["<b>2 Blocks</b><br/>process logic, toolpath planner, motion, placement optimiser"]
    L1["<b>1 Robot</b><br/>robot adapters, robot library, closed-form IK, cell model"]
    L0["<b>0 Engine</b><br/>graph runner, safety gates, types, cell memory, plugins, SDK"]
    L5 --> L4 --> L3 --> L2 --> L1 --> L0
```

For readers who work with robots:

- **ROS 2 Lyrical** with MoveIt 2 for planning and Gazebo for physics. The
  real arm and the simulated one use the same controllers, so one motion
  layer drives both.
- **Closed-form inverse kinematics** in C++ for every UR model and for
  spherical-wrist arms, plus numeric IK for any arm given by DH values.
- **Placement optimiser:** grid and CMA-ES searches over the robot base and
  part pose, every point tried in all eight arm postures, graded on
  joint-limit margin, dexterity, collisions and joint travel; CPU or GPU.
- **Toolpath planner:** tool-aware patterns on any triangulated or B-rep
  surface, tool frames TF1–TF5, stand-off and approach, keep-out masks,
  probing for parts that differ from their CAD.
- **Robot library:** Universal Robots, 19 FANUC and 15 ABB families from
  their makers' description files, plus NVIDIA SimReady models (FANUC CRX,
  Standard Bots), props and grippers.
- **The engine and the process logic have no GUI code**, so they are
  tested and reused on their own.

## Where it stands, and what is next

Proven so far, in simulation unless it says otherwise:

- The full loop: CAD → toolpaths → placement → run, with the polished path
  traced in 3D.
- The closed loop of a part: polished, measured, corrected only where it is
  out, and brought into spec (on simulated measurements).
- The real-robot path end to end on the robot maker's driver with **mock
  hardware**: controllers, planning, workflows at a speed limit.
- Dark Factory shifts: stations visited, jobs run, a failed inspection
  retried, the pad changed, a report written. The factory simulation agrees
  with queueing theory: cells in parallel add their rates, and a line runs
  at its slowest cell.
- Seven robots on three lines make one product in 11 operations, with parts
  held, handed over, fitted and measured, and a failing part reworked and
  then rejected. Forces are not calculated, and no part has yet been made
  on real robots.

Next on the roadmap:

1. **First runs on a physical arm**, at a low speed limit with a person at
   the emergency stop.
2. **Real cell I/O:** gripper, gauge and pad changer through the robot's
   digital I/O (simulated today).
3. **Force-controlled contact** for constant polishing pressure, with a
   force/torque sensor at the flange.
4. **Several real cells together**, as several simulated cells already run.
5. **Execution on FANUC and ABB** arms; planning and layout already support
   them.
6. **Closed-loop quality on a real gauge or scanner.**
7. **AI on the line:** image detection of each part, one list of what the
   AI is not sure of, and models that learn from the plant's own answers
   ([AI in the cell](#ai-in-the-cell)).

## Testing and quality

- **More than 1,200 unit and lint tests** (pytest, flake8, pep257, mypy)
  across the packages, run by CI on every push.

- **31 end-to-end checks** that drive the real Studio window without a
  display, each in a scratch home folder and its own ROS domain: from CAD
  import to a seven-robot shift and the HMI on a phone. A git hook allows
  a push only after all 31 have passed on that exact commit.

## Safety

Process Studio plans and sends robot motion. It is **not a safety system
and is not safety-rated**. People are kept safe by the robot controller's
safety functions, the cell's guarding and emergency stops, and a risk
assessment of the whole cell (ISO 10218-2) before use. The real-robot path
has been tested on the driver's mock hardware only: on a real arm, start at
a low speed limit with the emergency stop in reach. Figures from the
simulation are marked as simulated, never as measured.

## Open-source parts

Two parts of Robot Process Studio are published on their own, without
ROS, with their own tests and CI:

| Repository | What it is |
|---|---|
| [analytic-ik](https://github.com/Aakashluharpanchal/analytic-ik) | Closed-form inverse kinematics in C++ with Python bindings: UR arms (settable DH) and six-axis arms with a spherical wrist, read from their URDF. Every joint solution, a few microseconds per pose. |
| [urdf-fk](https://github.com/Aakashluharpanchal/urdf-fk) | Forward kinematics from a URDF in one small Python file: where a frame is, from the joint values, without listening to `/tf`. |

## Source code

The source code of Robot Process Studio is private. Employers, partners
and investors can see it on request:

- a recorded demo, or a live demo of Studio, the simulation and the HMI;
- a guided walk through the code;
- read access to the repository for a limited time.

Contact: through [my portfolio](https://aakashluharpanchal.github.io) or
[GitHub](https://github.com/Aakashluharpanchal).

## Licence

Copyright © 2026 Aakash Luharpanchal. All rights reserved. The text
and images in this repository may be viewed and linked, but not copied or
reused without permission. The open-source parts above have their own
licences.

---

<sub><picture><source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-dark.png"><img src="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-light.png" width="14" alt=""></picture> <b>Aakash Luharpanchal</b> · robotics engineer · maker of <a href="https://github.com/Aakashluharpanchal/robot-process-studio">Robot Process Studio</a> · <a href="https://aakashluharpanchal.github.io">aakashluharpanchal.github.io</a></sub>
