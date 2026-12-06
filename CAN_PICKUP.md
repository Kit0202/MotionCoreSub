# Camera-guided selection from four cans

Start the pickup backend to display Cola, Tuna, 100PLUS and Pepsi **together on
one table**. Each is a separate free body with its own size, mass, collision
geometry and label. The app's dropdown selects the requested pickup type; it
never replaces, moves or resets any can.

## Install and run

Stop the old backend first, then from the project folder:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-vision.txt
.\RUN_PICKUP.bat
```

In another terminal:

```powershell
cd mobile_app
flutter pub get
flutter analyze
flutter test
flutter run
```

Use the app's Server connection setting, for example `http://192.168.0.93:8000`
while that is the laptop's current LAN address. Phone and laptop need a reachable
network. Only one backend should use port 8000. `RUN_RL.bat` retains the separate
walking/gesture scene.

## App workflow

1. All four cans are already on the table.
2. Choose **Can to pick up**, for example Pepsi.
3. **Find selected can** scans every visible tabletop object. The image marks
   recognised cans and highlights the selected match in green. The app lists
   all recognised types and the selected match's confidence and world position.
4. **Detect & pick up** always takes a fresh RGB-D scan, classifies the objects,
   finds exactly one match to the requested type, then plans from that object's
   depth-estimated position. Missing, uncertain or duplicate matches block motion.
5. Wait for **HOLDING**. The can remains physically held until **Place can**.
6. **Place can** aligns the can upright above its scan position and lowers it
   slowly with the grip closed. It checks sustained physical table support
   before opening the thumb. It then disengages the fingers at table level,
   verifies the grip is clear, and lifts/withdraws the empty hand. Completion
   requires the can to remain upright and supported on the table.
7. Choose another target without resetting. Small shifts while releasing are
   possible; this is tabletop placement, not an insertion/precision assembly task.

The nearer hand is selected from the detected object's side of the table. The
left hand uses mirrored finger targets. The short tuna can uses a small wrist
roll to keep its contacts on the can sides. Vertical approach waypoints provide clearance between adjacent cans. After
the can is supported and the fingers disengage, the empty arm withdraws behind
the table to clear the camera view. The scene has been tested for this
spaced layout; it is not a general collision-avoidance planner.

**Stop** pauses the arm while retaining its grip target; physics and balance
continue. **Continue** resumes a paused pickup or placement. Selection is blocked
while moving, paused or holding. **Reset scene** explicitly restores the robot
and all four cans; it retains the requested type. It is the only normal app
operation that resets object poses. Reset after a failed grasp or lost balance.

## Conveyor delivery

From the project folder, start the two-table simulator in PowerShell. The conveyor
gait is tested with MuJoCo 3.10.0:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-conveyor.txt
.\.venv\Scripts\python.exe run_backend.py --viewer --conveyor
```

Tap **Start conveyor**, wait for the belt to stop, then tap **Detect & pick up**.
The robot checks its grasp, walks sideways to the second table and releases the
can once the table supports it. **Stop** and **Continue** pause and resume the
carry. **Feed next can** resets the scene for another trial.

## Perception and physics

A torso-mounted, downward-looking simulated RGB-D camera renders RGB and metric
depth. Calibrated depth points above the known 85 cm tabletop are clustered in
an XY occupancy grid. Each separate object gets a masked 64x64 RGB crop, classified
by the bundled CNN. Type matching happens after classification. The detector
receives images, camera calibration and the requested type; it never receives
object IDs, selected-object coordinates or simulator segmentation ground truth.

The arm's target position comes from camera depth, not a predefined slot. Tests
also swap Cola and Pepsi slots: the requested red can must be located and picked
up at its new position. Simulator object IDs are used separately to verify
physical contact/holding of the requested body, not as classifier inputs.

The robot uses the bundled articulated three-finger G1 model, joint torques and
a double-support standing controller. All four cans retain free joints. Grasping
uses opposing finger contact and friction, with no weld, mocap attachment, root
pinning, object teleport during pickup or applied support force. HOLDING requires
60 samples over three simulated seconds with opposing contact, more than 8 cm
of lift, and no table support. Untargeted cans must remain within 15 mm of their
settled positions during tested pickups and placement.

| Can | Diameter | Height | Simulated mass |
|---|---:|---:|---:|
| Cola | 65 mm | 115 mm | 352 g |
| Tuna | 82 mm | 58 mm | 182 g |
| 100PLUS | 63 mm | 125 mm | 342 g |
| Pepsi | 65 mm | 120 mm | 352 g |

These are stylised presets, not manufacturer-certified specifications or exact
branded assets. The CNN was trained on synthetic crops of these four designs;
`vision_assets/training.json` records synthetic validation. Colors and shapes
are its principal cues. There is no label OCR or real-can image training. Green
cans are the trained unknown examples; rejection of arbitrary unknown objects
is not guaranteed. This update does not connect a physical robot camera.

Known tabletop calibration, upright cans, a clear view and adequate spacing are
required. Touching/occluded objects may merge or fail localisation. Missing,
uncertain (<90% confidence), duplicate or out-of-reach target detections prevent
arm motion. Arbitrary clutter, obstacle avoidance, walking toward cans, carrying
while walking and real hardware are outside this demonstration's validation.

## API and validation

- `POST /robot/can` with `{"canType":"pepsi"}` changes only the target.
- `POST /robot/action` with `{"action":"SCAN"}` scans and identifies that target.
- `GRAB` scans afresh, then picks the matched object; `PLACE` puts it down after confirming table contact.
- `GET /robot/status` supplies `selectedCan`, `tableCans`, actions and `vision`.
  `vision.detections` contains all camera candidates; the top-level match is the
  selected target. `TARGET_NOT_FOUND` or `AMBIGUOUS` prevents pickup.
- `GET /robot/camera` returns the last annotated JPEG, or 404 before a scan.
  This is a snapshot, not live video. Target changes/reset invalidate it.

Camera rendering/inference runs on the simulation owner thread. Image requests
return cached bytes and never create rendering contexts.

```powershell
.\.venv\Scripts\python.exe -m pytest -q tests/test_multi_can_vision.py tests/test_can_selection.py tests/test_can_vision.py tests/test_pickup_controller.py tests/test_server.py tests/test_can_pickup.py
```

Headless Linux needs `MUJOCO_GL=egl`. Flutter runtime/layout checks must run
locally; parsing Dart source alone does not verify the phone app.

The standalone `python scripts/grab_can.py --headless --can tuna` retains its
single-can, preset-position physics evaluation. The four-can scene and camera
selection workflow are provided by the pickup backend/mobile app.


## Sustained grip correction

The pickup controller now continues solving the commanded world wrist pose while
holding or paused, instead of freezing the last arm joint angles as the base
balances. Finger targets remain closed. The previous setup could creep several
centimetres within 10–20 simulated seconds despite opposing finger contact.

After HOLDING verifies the grasp, the scene enables two MuJoCo NoSlip friction
post-processing iterations to suppress contact creep. The ordinary contact solver
is retained during approach/lift and restored before releasing the supported
can, a fresh pickup or Reset. Placement keeps the grip-stabilising pass active
through lowering and support verification; Continue restores the phase setting. Stop while physically holding also enables the friction pass.
The friction cone, friction coefficients and can masses are unchanged. There is still no
attachment, can pose reset, hidden support force or frozen simulation during a
hold. Loss of physical contact/height continues to report a lost grip.

This follows MuJoCo's documented friction-slip controls:
https://mujoco.readthedocs.io/en/stable/modeling.html#preventing-slip
NoSlip is a friction solver setting, not a guarantee of exact sticking or a
real-hardware grasp controller. Validation remains limited to these simulated
models and layouts; touching/cluttered objects and different contact materials
need separate tests.

`tests/test_grip_stability.py` extends verification to sixty simulated seconds
per can, measuring displacement relative to the hand, opposing contact, table
clearance and balance, then exercises Stop and Place. It also pauses during the
initial hold verification, waits thirty simulated seconds and resumes. Run:

```powershell
.\.venv\Scripts\python.exe -m pytest -q tests/test_grip_stability.py
```


## Table-supported placement

Place is now an asynchronous contact-gated motion rather than the old timed
clearance drop. Its stages are: align upright; lower at about 3.5 cm/s; verify
support for 0.2 simulated seconds; open thumb; open fingers while the can stays supported; return the empty
arm along a collision-checked joint path; close the empty thumb to neutral;
return to a clear resting posture; verify upright table support. For inner-table targets the left arm
uses a joint-space raising posture to avoid an alternate wrist IK branch on
consecutive pickups. Duration depends
on the return path, and the controller may wait for contact to settle. The mobile progress follows placement state,
not a fixed seven-second timer. Stop freezes phase progress and retains the
current grip/pose; Continue resumes that phase.

The controller uses MuJoCo object pose and can–table contact forces as simulated
feedback. Support must exceed 60% of the preset weight, with the can near the
table, upright and moving slowly, before release starts. It checks that opposing grip and finger load have cleared before retreating.
The empty-arm planner checks the table, all cans and the robot body, using
a private kinematic model without changing the live can poses. If the table cannot be
reached or the grip cannot clear, it reports an error and halts the release or
retreat. It does not fall back to an airborne drop. These simulation feedback
signals would require real force/tactile sensing and object tracking on hardware.

The thumb's open command moves its proximal joint past zero to clear the root
pad; zero alone could leave it pinching the can. Placement keeps the can free:
no attachment constraints, object-pose writes or added support forces are used.

`tests/test_table_placement.py` checks all four types, measured table load before
opening, slow descent, table-level release/withdrawal (under 3 mm base clearance),
an upright final pose, and refusal to open when the table is absent. Other tests
cover sixty-second holds, Stop/Continue and consecutive picks/placements.

```powershell
.\.venv\Scripts\python.exe -m pytest -q tests/test_table_placement.py
```
