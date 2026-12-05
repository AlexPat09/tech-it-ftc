# YOLO + Pedro Pathing autonomous: plan

OpMode: **YOLO Ball Auto** (`alexp/YoloBallAuto.java`). Tunable numbers: `alexp/config/YoloAutoConfig.java`
(also live in FTC Dashboard, *Config* tab, at http://192.168.43.1:8080/dash).

**Students:** start with [YOLO_AUTO_STUDENT_GUIDE.md](YOLO_AUTO_STUDENT_GUIDE.md). This file is the short technical
plan.

## What it does

**One ball, then score.** The intake and the shooter both spin from the moment PLAY is pressed. A ball that enters
the intake goes **straight into the shooter and fires forward**. So the robot must already be **facing the goal when it
picks the ball up**. Picking up the ball and shooting it are the same move.

```
 SCAN ──► SEARCH_LINE ──► AIM ──► APPROACH ──► VERIFY ──► PICKUP ──► SHOOT_WAIT ──► PARK ──► DONE
  │  look straight,  │ drive slowly,  │ stop, face the   │ drive to a spot   │ stop, look    │ drive through the  │ wait for
  │  right, left     │ YOLO watching  │ ball, measure it │ BEHIND the ball   │ again, fix    │ ball, facing the   │ the shot
  │                  │                │ (5 frames)       │ on the goal line  │ the estimate  │ goal (slow)        │
  └─ no ball by the end of the line ──────────────────────────────────────────────────────────────► PARK
```

## The coordinates, in plain words

All positions are in **inches**, measured from **where the robot's center starts**.

```
                +Y (robot's LEFT)
                 ▲
                 │
   start ──► [ROBOT]────────────────►  +X (the way the robot faces at the start)
   (0, 0)        │
                 │            ● GOAL  (60, -24): 60 in ahead, 24 in to the RIGHT  (right = minus Y)
```

- `(30, 0)` = 30 inches straight ahead of the start.
- `(30, 10)` = 30 ahead, 10 to the left. `(30, -10)` = 30 ahead, 10 to the right.
- Heading `0°` = facing the start direction. Positive heading = turned **left**. `-90°` = facing right.

**To measure the goal:** put the robot at its start spot. Measure how far ahead the goal is (that's `GOAL_X`) and how
far to the right it is (that's `GOAL_Y`, with a **minus** sign because it's on the right).

## How a ball becomes a spot on the field

1. **YOLO** gives the ball's box in the 640x480 picture and its angle (`horizontalAngleDeg`, **+ = right**).
2. **Distance** from the box size: `distance ≈ ball diameter × 822 ÷ box width (px)` (822 = C270 focal length at
   640x480). The camera height is removed with Pythagoras to get the distance along the floor.
3. **Robot-relative spot:** camera offset + distance in the direction of the angle. Pedro measures angles
   counter-clockwise (+ = left), so the YOLO angle is **flipped**. The old stub had this backwards and would have
   turned away from the ball.
4. **Field spot:** rotate by the robot heading and add the robot position. The robot pose used is the one **at the
   moment the photo was taken**, not the current one (`PoseHistory`). YOLO runs at ~10 FPS, so a frame is 100-200 ms
   old. At search speed that's 2-4 inches.
5. **Confirm:** a ball must appear in 2 frames in a row at about the same spot, which rejects one-frame false
   positives. Then the robot **stops and measures 5 frames** while still. The median is the estimate.

## How the pickup path is built (`PickupPlanner`)

```
                    approach ●───── pickup line ─────► ● ball ─ ─ ─ ─ ─ ─ ─ ─ ─► ● GOAL
                  (20 in behind)    (slow, heading     (intake passes 4 in
                                     locked on goal)    past the ball's center)
```

- **Shot heading** = direction from the ball to the goal.
- **Approach point** = 20 in behind the ball on that line. The robot drives there **facing the ball** (Pedro
  `facingPoint`), so the camera keeps it in view.
- **Never touch the ball by accident:** the intake is always on, so touching the ball from the wrong side would shoot it
  the wrong way. If the straight line to the approach point passes closer than `CLEARANCE_IN` (15 in) to the ball, the
  path goes **around** it on a circle, in segments that stay outside the clearance circle.
- **VERIFY** at the approach point: the robot is still, facing the ball from 20 in, the best possible view. If the
  new estimate moved more than 3 in, it re-plans (at most twice).
- **PICKUP:** a straight line through the ball at `PICKUP_SPEED` (15 in/s, Pedro `maxPathSpeed`), heading locked on
  the goal. The ball fires on the way.

## Phases

| Phase | What | Status |
|---|---|---|
| **1. Skeleton** | Sync the newer `Yolo26Processor` (backup ONNX model for the PC emulator, photo saving). State machine, ball localization, latency compensation, pickup planner, telemetry, time guard | **Done in this change** |
| **2. Measure the robot** | Fill in `CAMERA_FORWARD_IN`, `CAMERA_HEIGHT_IN`, `INTAKE_FRONT_IN`, `GOAL_X/Y`, `SEARCH_END_X/Y`, `PARK_*` | You, on the field |
| **3. Check the distance estimate** | Put a ball at 24, 36, 48, 72 in. Compare with telemetry `Ball (robot)`. If it's off by a constant ratio, adjust `CAMERA_FX_PX` | On the field |
| **4. Tune the drive** | `SEARCH_SPEED`, `PICKUP_SPEED`, `APPROACH_BACKOFF_IN`, `CLEARANCE_IN`, `SHOOT_WAIT_MS` | On the field |
| **5. Shooter power vs distance** | The shot distance changes with where the ball was. Build a table distance → shooter power and set it before PICKUP | Next |
| **6. Better data** | Press X during INIT of **YOLO Ball Auto** to save robot-camera photos, label, retrain (see `YOLO26.md` in techit_control) | Ongoing |
| **7. Nice to have** | Dashboard field overlay (robot, ball, goal, path); re-measure while approaching; a ball sensor (motor current or color sensor) to know the shot happened | Later |

## Tuning checklist (first time on the field)

1. INIT the OpMode with a ball in front of the robot. Telemetry during INIT shows the detections, YOLO FPS and the
   estimated ball spot, without moving. Check `Ball (robot)` is roughly right (x ahead, y left).
2. `Frame age` in telemetry should be ~100-250 ms. If it shows something huge or negative, the camera clock isn't
   `System.nanoTime()` and latency compensation falls back to the current pose (`Pose @ frame: current`).
3. Run with the shooter **unplugged or at low power** the first times, to watch the path safely.
4. If the robot turns **away** from the ball in AIM, the camera angle sign is wrong for this mount: report it.
