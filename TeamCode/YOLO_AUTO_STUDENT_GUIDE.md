# YOLO Ball Auto: A Student Guide

In autonomous, our robot finds a yellow ball **by itself**, drives behind it, and picks it up while facing the goal, so
the shooter scores it. Two tools work together:

- **YOLO** (the eyes): an AI model that finds balls in the webcam picture.
- **Pedro Pathing** (the legs): a library that drives the robot along paths, and always knows where the robot is.

This guide explains how the OpMode **YOLO Ball Auto** works, how to run it safely, and how to tune it. If you have
written an OpMode before, you're ready.

**New to YOLO?** Read the YOLO student guide first, at least its section 1. It's in the `techit_control` folder:
`FtcRobotController/TeamCode/YOLO_STUDENT_GUIDE.md`.

**Just want to run it?** Read [section 2](#2-run-it-safely-the-first-time) and
[section 8](#8-tune-it-on-the-field).

**Contents**

1. [The big idea](#1-the-big-idea)
2. [Run it safely the first time](#2-run-it-safely-the-first-time)
3. [Where is everything? Coordinates](#3-where-is-everything-coordinates)
4. [From a box in the picture to a spot on the field](#4-from-a-box-in-the-picture-to-a-spot-on-the-field)
5. [Planning the pickup](#5-planning-the-pickup)
6. [The state machine](#6-the-state-machine)
7. [Pedro Pathing cheat sheet](#7-pedro-pathing-cheat-sheet)
8. [Tune it on the field](#8-tune-it-on-the-field)
9. [Challenges](#9-challenges)
10. [When something goes wrong](#10-when-something-goes-wrong)
11. [Words to know](#11-words-to-know)
12. [Where everything is](#12-where-everything-is)

## 1. The big idea

When you press PLAY, the **intake and the shooter start spinning** and keep spinning. A ball that enters the intake
goes straight into the shooter and **flies out the front right away**.

So picking up the ball *is* the shot. If the robot faces the wrong way when it touches the ball, the ball flies the
wrong way. **The robot must face the goal at the moment it picks up the ball.**

That gives us the plan:

```
  1. LOOK          2. SEARCH         3. AIM            4. GO BEHIND       5. CHECK         6. PICK UP + SHOOT
  turn in place:   drive slowly,     stop, face the    drive to a spot    stop, look       drive through the
  straight,        YOLO watching     ball, measure it  behind the ball,   again, fix the   ball, facing the
  right, left                        5 times           on the goal line   plan if needed   goal. Ball fires!

                                                                          7. WAIT for the shot, then 8. PARK
```

In the code, each step is a **state**: `SCAN`, `SEARCH_LINE`, `AIM`, `APPROACH`, `VERIFY`, `PICKUP`, `SHOOT_WAIT`,
`PARK`, `DONE`. [Section 6](#6-the-state-machine) explains them.

## 2. Run it safely the first time

You need:
- the robot, with the Logitech C270 webcam plugged into the Control Hub;
- the Driver Station;
- a ball;
- a tape measure.

1. **Install the app.** In Android Studio, open the `tech-it-ftc` project, pick **REV Robotics Control Hub** in the
   device list, then press **Run 'TeamCode'**. The app is big (about 86 MB), so a USB cable is faster than Wi-Fi.
2. **Check the robot configuration.** These names must match:

   | Device | Name in the configuration |
   |---|---|
   | Webcam | `Webcam 1` |
   | Drive motors | `fld`, `frd`, `bld`, `brd` (front/back, left/right) |
   | Odometry computer (goBILDA Pinpoint) | `pinpoint` |
   | Intake motor | `intm` |
   | Shooter motor | `outm` |

3. **Check what YOLO sees, without moving.** On the Driver Station, pick the autonomous **YOLO Ball Auto** and press
   **INIT** (not PLAY). The robot doesn't move during INIT. Put a ball in front of it. The telemetry shows something
   like this:

   ```
   INIT: point the camera at a ball. The robot won't move. X = save a photo.
   Ball (robot) : 46.3 in ahead, 6.9 in RIGHT  (91% sure)
   Ball distance : 39.9 in along the floor, angle +10.0 deg (+ = right)
   Photos saved : 0  (press X on gamepad 1)
   YOLO : 10.2 FPS, 1 boxes, frame age 140 ms
   Pose @ frame : current
   Model : yolo/balls26n_256x192_int8.tflite (LiteRT 1.4.2, XNNPACK, 3 threads)
   ```

   `Ball (robot)` is where the robot thinks the ball is, measured from the **center of the robot**.

> **Try it**
> - Measure the real distance from the robot's center to the ball with a tape measure. Is the telemetry close?
> - Move the ball to the left. Does it say LEFT?
> - Move the ball far away. At what distance does the `Ball` line disappear? (Answer: when YOLO stops finding it,
>   or past `MAX_BALL_RANGE_IN`, 96 in.)
> - Put the ball at the very edge of the picture. The ball line disappears: a ball cut off by the edge looks smaller
>   than it is, so the code ignores it on purpose.

4. **The first real run.** Before you press PLAY:
   - Put the robot on the field at its **start spot**. Every position is measured from there
     ([section 3](#3-where-is-everything-coordinates)).
   - **Unplug the shooter** or lower its power for the first runs, so nobody gets hit by a ball.
   - Keep a finger on **STOP**.
   - Watch the `State` line in the telemetry. It tells you which step the robot is on.

**See the camera live:** connect a laptop to the robot's Wi-Fi and open **http://192.168.43.1:8080/dash** (FTC
Dashboard). The camera view shows YOLO's boxes. Close the page during real matches: sending pictures costs CPU.

## 3. Where is everything? Coordinates

To drive somewhere, the robot needs numbers. We measure every position in **inches**, from **where the center of the
robot starts**:

```
                       +Y  (the robot's LEFT)
                        ▲
                        │      (30, 10) = 30 ahead, 10 left
                        │          ●
                        │
       START ───► [ROBOT]─────────────────────────────►  +X  (the way the robot faces at the start)
       (0, 0)           │
                        │          ●  (30, -10) = 30 ahead, 10 RIGHT
                        │
                        │                      ◆ GOAL (60, -24) = 60 ahead, 24 to the right
```

The rules:
- **X** = how far **ahead** of the start.
- **Y** = how far to the **left**. To the **right** means a **minus** sign.
- **Heading** = which way the robot faces:

  | Heading | The robot faces |
  |---|---|
  | 0° | the same way as at the start |
  | +90° | left |
  | −90° | right |
  | 180° | backward |

  Positive angles turn **left** (counter-clockwise), like in math class.

**In the code**, Pedro Pathing wants angles in **radians**, not degrees. Use `Math.toRadians(90)` to convert.

**Why not measure from a corner of the field?** You can. Pedro Pathing also supports a whole-field frame. But
"inches from where the robot starts" is easy to measure with a tape, and it's what this auto uses.

> **Try it**
> 1. The goal is 50 in ahead of the start and 30 in to the right. What are `GOAL_X` and `GOAL_Y`?
> 2. A ball is at (20, 15). Is it on the robot's left or right at the start?
> 3. The robot faces heading −90°. Which way is it looking?
>
> <details><summary>Answers</summary>
>
> 1. `GOAL_X = 50`, `GOAL_Y = -30` (right means minus).
> 2. Left (Y is positive).
> 3. To the right of where it started.
> </details>

## 4. From a box in the picture to a spot on the field

YOLO gives us a **box** in the picture. To drive to the ball, we need a **spot on the field**. The code does this in
[`BallLocalizer.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/BallLocalizer.java), in five steps.
We'll follow one example all the way through: **a box 60 pixels wide, 10° right of center.**

### Step 1: how far is the ball? Use its size

A ball looks smaller when it's farther away. If you know its real size, its size in the picture tells you the
distance:

```
distance = real diameter × 822 ÷ width in pixels
```

- **822** is the C270 webcam's **focal length** in pixels, at 640 × 480. It's a property of the lens.
- Our ball is 7.5 cm = **2.95 in**.

**Example:** 2.95 × 822 ÷ 60 = **40.5 in** from the camera lens to the ball's center.

| Distance from the robot's center | Box width (about) |
|---|---|
| 24 in | 133 px |
| 36 in | 82 px |
| 48 in | 58 px |
| 72 in | 37 px |

Notice: from 48 in to 72 in, the box only shrinks by 21 pixels. **Far balls are hard to measure.** One pixel of error
matters more. That's why the robot stops and measures again when it gets closer.

### Step 2: distance along the floor

The camera is up high (8 in) and the ball's center is low (1.5 in). So the 40.5 in is a slanted line. We want the
distance **along the floor**. That's a right triangle, so we use **Pythagoras**:

```
        camera ●
               │╲
     6.5 in    │  ╲   40.5 in (slanted)
     (8 - 1.5) │    ╲
               └─────● ball
                 ?  = √(40.5² − 6.5²) = 39.9 in along the floor
```

### Step 3: which direction? Flip the sign!

YOLO tells us the ball is **+10°**, which means 10° to the **right**.

But Pedro Pathing counts angles the other way: **+ means left**. So we flip the sign: the direction is **−10°**.

```java
double bearing = -Math.toRadians(d.horizontalAngleDeg);  // YOLO: + = right. Pedro: + = left.
```

> **A real bug we found.** The first version of this auto forgot this minus sign. The robot would have turned
> *away* from every ball. Always check which way angles are counted!

### Step 4: where is it compared to the robot?

The camera is 7 in ahead of the robot's center. From the camera, go 39.9 in in direction −10°. With some
trigonometry:

```
ahead = 7 + 39.9 × cos(−10°) = 7 + 39.3 = 46.3 in
left  = 0 + 39.9 × sin(−10°) =   −6.9 in   (minus: it's 6.9 in to the RIGHT)
```

This is exactly what the INIT telemetry showed in [section 2](#2-run-it-safely-the-first-time).

### Step 5: where is it on the field?

Now we need to know where the robot is. Pedro Pathing always knows this from the **odometry pods** (the small
wheels under the robot, read by the Pinpoint).

- **If the robot faces heading 0°** at (12, 0), just add: the ball is at (12 + 46.3, 0 − 6.9) = **(58.3, −6.9)**.
- **If the robot is turned**, "ahead" isn't +X anymore. The code turns the arrow first. This is a **rotation**:

  ```java
  fieldX = robotX + ahead * cos(heading) - left * sin(heading);
  fieldY = robotY + ahead * sin(heading) + left * cos(heading);
  ```

  Example: the robot is at (20, 10) facing 90° (left). "Ahead" is now +Y, and the robot's "left" is now −X. The
  ball is at **(26.9, 56.3)**.

### The photo is a little old

YOLO needs about a tenth of a second for each picture. If the robot is driving at 18 in/s, it moved **about 2 to 4
inches** between the photo and the answer. If we used where the robot is *now*, the ball would land in the wrong spot.

So the code keeps a short diary of where the robot was, about 100 times per second
([`PoseHistory.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/PoseHistory.java)). Each photo has a
timestamp. The code looks up where the robot was **when the photo was taken**. Telemetry shows
`Pose @ frame : matched (latency-compensated)` when this works.

### Don't trust one photo

YOLO sometimes makes mistakes: a box for one frame on something that isn't a ball, or a box a bit too big. So:

1. **While searching**, a ball must appear in **2 photos in a row** at about the same spot (`CONFIRM_FRAMES`).
2. **Then the robot stops** and takes **5 photos** while standing still (`MEASURE_FRAMES`).
3. It uses the **median**: sort the numbers and take the middle one.

Why the median and not the average? Imagine 5 distance readings: 30, 31, 30.5, **45** (a glitch), 30.8.
- Average: 33.5 in, pulled away by the glitch.
- Median: sort them (30, 30.5, **30.8**, 31, 45) and take the middle: **30.8 in**. The glitch is ignored.

## 5. Planning the pickup

This is done in
[`PickupPlanner.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/PickupPlanner.java).

### Get behind the ball

Remember: the robot must face the goal when it touches the ball. So it needs to come **from behind the ball**, on the
line from the goal through the ball:

```
    approach spot ●────── pickup line ──────► ● ball ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─► ◆ goal
    20 in behind      (slow, always facing     the intake passes 4 in
    the ball          the goal)                past the ball's center
```

**Example:** the ball is at (30, 5) and the goal at (60, −24).

| What | How | Result |
|---|---|---|
| **Shot heading** | direction from the ball to the goal | −44° (to the right) |
| **Approach spot** | 20 in from the ball, on the other side from the goal | (15.6, 18.9), facing −44° |
| **Pickup end** | where the robot's center stops: the intake front is 4 in past the ball | (26.4, 8.5) |
| **Shot distance** | from the ball to the goal | 41.7 in |

### Don't touch the ball by accident

The intake is always on. If the robot drives over the ball on its way to the approach spot, it picks it up facing the
wrong way and shoots it into nowhere.

So the planner checks the straight line to the approach spot. If that line passes closer than **15 in**
(`CLEARANCE_IN`) to the ball, the robot goes **around** the ball instead:

```
                   ●───────●
                 ╱           ╲
     approach ●   ( 15 in  ● )   ● robot (on the goal side of the ball)
                 ╲   ball    ╱
                   ●───────●
```

The corners are placed so that every straight piece stays at least 15 in from the ball. The robot takes the shorter
way around.

### Keep the ball in sight

While driving to the approach spot, the robot **faces the ball** (Pedro's `facingPoint`). The camera keeps watching
it, and when the robot arrives, it already faces the goal, because the ball is between the robot and the goal.

### Check again before picking up (VERIFY)

At the approach spot, the robot is still and only 20 in from the ball: the best view it will get. It takes 5 more
photos. If the ball turns out to be more than 3 in from where we thought (`REPLAN_TOLERANCE_IN`), it plans again, at
most 2 times (`MAX_REPLANS`). Then it drives slowly (`PICKUP_SPEED`, 15 in/s) through the ball.

## 6. The state machine

A **state machine** is a way to write a program that does one step at a time. A traffic light is a state machine:
it's GREEN, then YELLOW, then RED, and it has a rule for when to switch.

Our auto has 9 states:

| State | What the robot does | It moves on when... |
|---|---|---|
| `SCAN` | Stays at the start and turns: straight, 35° right, 35° left. Waits half a second at each. | it sees a ball → `AIM`. After the 3 directions → `SEARCH_LINE` |
| `SEARCH_LINE` | Drives slowly (18 in/s) to the end of the search line | it sees a ball → `AIM`. At the end with no ball → `PARK` |
| `AIM` | Stops, turns to face the ball, takes 5 photos | it measured the ball → `APPROACH`. Ball lost → back to searching |
| `APPROACH` | Drives to the spot behind the ball, facing it | it arrives → `VERIFY` |
| `VERIFY` | Stops, takes 5 photos, re-plans if needed | the plan is good → `PICKUP` |
| `PICKUP` | Drives slowly through the ball, facing the goal. The ball fires! | it reaches the end → `SHOOT_WAIT` |
| `SHOOT_WAIT` | Stands still 1.5 s, so the ball goes through the shooter | the time is up → `PARK` |
| `PARK` | Turns the intake and shooter off, drives to the park spot | it arrives → `DONE` |
| `DONE` | Nothing | |

**Safety rule:** after 26 seconds (`AUTO_TIME_LIMIT_S`), if the robot is still searching or chasing, it gives up and
parks. Autonomous is only 30 seconds.

### How it looks in the code

`loop()` runs about 100 times per second. Each time, it does a quick check for the current state, and then it
**returns right away**:

```java
case SEARCH_LINE:
    if (ballConfirmed()) {              // saw the same ball in 2 photos?
        startAim(pose);                 //   yes: stop and face it
    } else if (!follower.isBusy()) {    // reached the end of the search line?
        lastEvent = "No ball found on the search line";
        startPark();                    //   yes: give up and park
    }
    break;                              // otherwise: keep driving, check again next loop
```

Each `startSomething()` method gives Pedro its new job (a path to follow, or a spot to hold) and switches the state.

> **Never use `sleep()` or a long `while` loop inside `loop()`.** Pedro needs `follower.update()` about 100 times
> per second to drive. If you wait inside `loop()`, the robot drives blind. To wait, check the time instead:
> `if (stateMs() > SHOOT_WAIT_MS) startPark();`

## 7. Pedro Pathing cheat sheet

Pedro Pathing knows where the robot is and drives it. The `Follower` is the object that does it:

| Code | What it does |
|---|---|
| `follower = Constants.create(hardwareMap)` | Creates the follower with our robot's settings (motors, odometry, tuning) from `pedro/Constants.java` |
| `follower.setPose(new Pose(0, 0, 0))` | "The robot is here now." We call it once, at INIT |
| `follower.update()` | Reads the odometry and drives the motors. **Call it once in every loop!** |
| `follower.pose()` | Where the robot is now: `pose.x()`, `pose.y()`, `pose.heading()` (radians) |
| `follower.follow(path)` | Starts driving along a path |
| `follower.hold(pose)` | Drives to one spot and stays there. Also used to turn in place |
| `follower.isBusy()` | `true` while it's still driving the path |

Making paths:

| Code | The path |
|---|---|
| `Paths.line(a, b)` | A straight line from pose `a` to pose `b` |
| `.constant(heading)` | ...always facing the same way |
| `.linear(a, b)` | ...turning smoothly from `a`'s heading to `b`'s heading |
| `.facingPoint(ball)` | ...always facing a point, like a camera following the ball |
| `.with(speedLimit(15))` | ...no faster than 15 in/s (our helper in `YoloBallAuto.java`) |
| `Paths.path(leg1, leg2, leg3)` | Several paths, one after the other, as one path |

Example from the auto, the slow search line:

```java
follower.follow(Paths.line(here, searchEnd).constant(0).with(speedLimit(SEARCH_SPEED)));
```

## 8. Tune it on the field

All the numbers are in
[`YoloAutoConfig.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/config/YoloAutoConfig.java). The ones
marked **PLACEHOLDER** are guesses: measure them!

**Change them without rebuilding:** in FTC Dashboard (http://192.168.43.1:8080/dash), open the **Config** tab, then
`YoloAutoConfig`. Changes work right away, but they're lost when the app restarts. When a value is good, **write it
into the Java file**.

### Step 1: measure the robot

| Number | How to measure it |
|---|---|
| `CAMERA_FORWARD_IN` | From the robot's center to the camera lens, going forward |
| `CAMERA_HEIGHT_IN` | From the floor to the camera lens |
| `INTAKE_FRONT_IN` | From the robot's center to the front of the intake |

The robot's center is the point the robot turns around. On a mecanum robot, it's usually the middle of the four
wheels.

### Step 2: measure the field

Put the robot at its start spot. Then measure, in inches:

| Number | What it is |
|---|---|
| `GOAL_X`, `GOAL_Y` | The goal: inches ahead, and inches to the left (**minus** if it's to the right) |
| `SEARCH_END_X`, `SEARCH_END_Y` | Where the search line ends |
| `PARK_X`, `PARK_Y`, `PARK_HEADING_DEG` | Where to park, and which way to face |

### Step 3: check the distance

Press INIT, put the ball at each distance, and fill in this table:

| Real distance (tape) | `Ball (robot)` ahead | Error |
|---|---|---|
| 24 in | | |
| 36 in | | |
| 48 in | | |
| 72 in | | |

- **Always too far, or always too close, by about the same percent?** Change `CAMERA_FX_PX`. Too far by 10%? Make it
  10% smaller.
- **Wrong by the same number of inches everywhere?** Check `CAMERA_FORWARD_IN`.

### Step 4: watch it drive, without shooting

Unplug the shooter, press PLAY, and watch:

| What you see | What to change |
|---|---|
| It turns **away** from the ball in AIM | The angle sign is wrong for your camera. Tell a mentor: the sign flip in `BallLocalizer.robotRelative()` |
| It doesn't notice a ball during the search | Drive slower (`SEARCH_SPEED`), or lower `MIN_CONFIDENCE` |
| It chases things that aren't balls | Raise `MIN_CONFIDENCE`, or `CONFIRM_FRAMES` to 3 |
| It bumps the ball on its way to the approach spot | Raise `CLEARANCE_IN` |
| It stops short of the ball and doesn't pick it up | Raise `PICKUP_OVERDRIVE_IN`, or check `INTAKE_FRONT_IN` |
| It pushes the ball away instead of picking it up | Lower `PICKUP_SPEED` |
| It waits a long time in AIM or VERIFY | Look at `Samples` in the telemetry. If YOLO can't see the ball, check `MAX_BALL_RANGE_IN` and the light |
| It parks before it finishes | Raise `AUTO_TIME_LIMIT_S`, or make the search shorter |

### Step 5: shoot

Plug the shooter back in. If the ball misses:
- **left or right:** the goal spot is wrong (`GOAL_X`, `GOAL_Y`), or the odometry drifted;
- **too short or too long:** the shooter power is wrong for that distance. See [challenge 7](#9-challenges).

Write every test in the **engineering notebook**: what you changed, and what happened.

## 9. Challenges

**Level 1: understand it**

1. **Coordinates:** measure the real goal position on our field and put it in `YoloAutoConfig.java`.
2. **Distance check:** fill in the table in [section 8, step 3](#step-3-check-the-distance). At what distance does
   the error get bigger than 3 in?
3. **Follow the states:** run the auto and write down every `State` it goes through, and how long each one takes.
   Which state takes the most time?
4. **Scan wider:** what changes if `SCAN_ANGLE_DEG` is 50 instead of 35? The webcam sees about 42° wide. Could the
   robot miss a ball between two scan directions?

**Level 2: change the code**

5. **Scan order:** the goal is on the right, so the scan looks right first. Change `scanHeading()` to look left
   first. Then put it back!
6. **Rumble when found:** make the gamepad rumble when the state switches to `AIM` (only works with gamepads that
   have rumble motors).
7. **Shooter power by distance:** a far shot needs more power than a close one. `plan.shotDistance()` gives the
   distance. Test 3 distances, write down the power that scores, and set the shooter power in `startPickup()` from
   your table.
8. **Draw it on the Dashboard:** FTC Dashboard can draw on a field picture. Draw the robot, the ball estimate and the
   goal (look up `TelemetryPacket` and `fieldOverlay()`).

**Level 3: make it smarter**

9. **Did we get it?** Right now, the robot doesn't know if it picked up the ball. When a ball goes in, the intake
   motor slows down for a moment and uses more current. Read it with `DcMotorEx.getCurrent(CurrentUnit.AMPS)` and
   find the jump.
10. **A second way to measure distance:** the ball is on the floor, and the camera's height is known. So the angle
    *down* to the ball (`verticalAngleDeg`) also gives the distance. Compute both, and compare which is better at
    48 in.
11. **Two balls:** change the plan so the robot picks up a second ball after the first shot.

## 10. When something goes wrong

| Problem | What to check |
|---|---|
| The OpMode stops at INIT with `Model not found` | The model file isn't in `TeamCode/src/main/assets/yolo/`, or `MODEL` in `YoloAutoConfig` has a typo |
| INIT shows `Ball : none usable` all the time | Is there a box? `YOLO : ... 0 boxes` means YOLO sees nothing: check the light and the camera. Boxes but none usable: the ball is at the edge of the picture, too far, or below `MIN_CONFIDENCE` |
| `Ball (robot)` says LEFT when the ball is on the right | Tell a mentor: the angle sign. Don't change anything else first |
| The distance is wrong | [Section 8, step 3](#step-3-check-the-distance) |
| `Pose @ frame : current` while driving | The photo times don't match the robot's clock, so latency compensation is off. It still works, just less accurately while moving |
| `frame age` is huge or negative | Same as above: the camera clock is different. Not dangerous |
| The robot doesn't move after PLAY | Check the drive motor names and directions in `pedro/Constants.java`. Do the Pedro tuning OpModes work? |
| It drives the wrong way, or the positions are mirrored | The odometry pod directions in `pedro/Constants.java` are wrong. Run the Pinpoint test OpMode |
| The intake or shooter spins the wrong way | `INTAKE_MOTOR_DIRECTION` in `IntakeConfig.java`, `OUTTAKE_MOTOR_DIRECTION` in `OuttakeConfig.java` |
| `Event : Lost the ball while aiming` | The ball left the picture while the robot turned, or the first estimate was more than 18 in off (`TRACK_GATE_IN`) |
| `Event : Time limit: parking` | It took too long. Make the scan or the search line shorter, or drive faster |
| YOLO is slow (below 5 FPS) | Close the Dashboard camera page. Check `YOLO_THREADS` is 3 |

## 11. Words to know

| Word | Meaning |
|---|---|
| **YOLO** | The AI model that finds balls in a picture. It gives boxes and how sure it is |
| **Box** | The rectangle YOLO draws around a ball, in pixels |
| **Confidence** | How sure YOLO is about a box, from 0 to 1 |
| **Focal length** | A number for how much the lens zooms. For our webcam at 640 × 480, it's 822 pixels |
| **Pedro Pathing** | The library that knows where the robot is and drives it along paths |
| **Follower** | The Pedro object that follows paths: `follower.follow(...)`, `follower.hold(...)` |
| **Pose** | A position and a direction: x, y (inches) and heading (radians) |
| **Heading** | Which way the robot faces. 0 = like at the start, + = turned left |
| **Radians** | Another unit for angles. 180° = π radians. Use `Math.toRadians()` |
| **Odometry** | Knowing where the robot is by measuring how its wheels moved. Ours uses two small pods and the goBILDA Pinpoint |
| **Coordinates** | Numbers for a position. Ours: inches ahead (X) and to the left (Y) of the start |
| **Robot-relative** | Measured from the robot ("46 in ahead of me"), not from the field |
| **Rotation** | Turning an arrow by an angle, with sin and cos |
| **Latency** | The delay between the camera taking a photo and the code getting YOLO's answer |
| **Median** | The middle number after sorting. Not fooled by one bad reading |
| **State machine** | A program that is in one state at a time and has rules to switch states |
| **Approach spot** | The spot behind the ball, on the goal line, where the pickup starts |
| **Shot heading** | The direction from the ball to the goal |
| **Clearance** | The safe distance the robot keeps from the ball before the pickup |
| **Placeholder** | A guessed number that must be replaced by a real measurement |

## 12. Where everything is

| What | Where |
|---|---|
| **The autonomous** (start here) | [`alexp/YoloBallAuto.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/YoloBallAuto.java) |
| **All the numbers to tune** | [`alexp/config/YoloAutoConfig.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/config/YoloAutoConfig.java) |
| Box in the picture → spot on the field | [`alexp/auto/BallLocalizer.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/BallLocalizer.java) |
| The approach spot and the paths | [`alexp/auto/PickupPlanner.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/PickupPlanner.java) |
| Where the robot was when a photo was taken | [`alexp/auto/PoseHistory.java`](src/main/java/org/firstinspires/ftc/teamcode/alexp/auto/PoseHistory.java) |
| Intake and shooter | `alexp/subsystems/Intake.java`, `Outtake.java` |
| Pedro settings (motors, odometry, tuning) | `pedro/Constants.java` |
| YOLO's own code (rarely changed) | `vision/yolo/` |
| The YOLO models | `TeamCode/src/main/assets/yolo/` |
| The plan and the next steps (for mentors) | [`YOLO_AUTO_PLAN.md`](YOLO_AUTO_PLAN.md) |
| How YOLO works, how to retrain it | `techit_control/FtcRobotController/TeamCode/YOLO_STUDENT_GUIDE.md` |

**Make YOLO better with robot photos:** during INIT of YOLO Ball Auto, press **X** on gamepad 1 to save what the
camera sees to `/sdcard/FIRST/yolo-photos/` on the Hub. Take photos from the start spot, with balls at different
distances and in different light. Copy them to a laptop with `adb pull /sdcard/FIRST/yolo-photos`, then follow
section 6 of the YOLO student guide to label them and retrain.
