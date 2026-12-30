

# Vision Setup Guide

This guide sets up the robot's AprilTag cameras. 

**You need:** a tape measure, a printed AprilTag from this season's field, a calibration board, and the programming laptop with Chrome or Edge installed.

You will use two files in the **robot project** folder (`biocore-2027`):

- **Vision Setup** is where you enter the camera settings.
- **Send to Robot** applies those to the robot.

## 1. Set up the cameras

Do these steps in exactly this order.

### Step 1: Name each camera

Open PhotonVision in a browser and give every camera its own nickname. You will type the same name in Vision Setup, with exactly the same spelling, capitals and spaces. Names are case-sensitive; for instance, `Intake` and `intake` are different names.

### Step 2: Calibrate each camera

1. Choose the resolution the camera will use during matches.
2. Calibrate at **that very same resolution**. If you change the resolution later, then you **must** calibrate again.
3. Calibrate every camera separately, even if they are the same model.
4. Mount the calibration board on something flat, and measure its printed squares precisely.

### Step 3: Turn on 3D mode and MultiTag

For each camera's AprilTag pipeline in PhotonVision:

1. Turn on **3D** mode.
2. On the **Output** tab, turn on **Do Multi-Target Estimation**.

MultiTag uses every tag in view at once, which is much more reliable than using one.

### Step 4: Measure each camera

Measure from the **center of the robot, on the floor**, to the center of the camera's **lens**. Use inches. If you cannot for some reason measure it, get the numbers from the CAD people.

Stand behind the robot and look the same way it faces. For each camera, write down:

- how far the lens is **in front of** or **behind** the center
- how far it is to the **left** or **right** of the center
- how high it is above the floor
- which way it faces, in degrees left or right of straight ahead
- how many degrees it tilts up or down

### Step 5: Enter the settings

1. Double-click **Vision Setup**. If it opens in another browser, please right-click it and open it with Chrome or Edge.
2. Press **Open vision.json**. The first time, find it in the robot project under `src`, `main`, `deploy`. After the initial time, the page remembers this file.
3. Pick the **field**. Use **Automatic** unless the event uses the other version. Ask the event staff whether their field is Welded or AndyMark.
4. Pick a camera and enter its numbers. You can also drag the camera on the picture, or drag the white dot on its beam to turn it. Typed numbers are more exact.
5. **Leans** is for a camera mounted crooked. Look from behind the camera: if its top leans right, choose Right. Leave it at 0 if the camera is straight.
6. Press **Save**. If you can't, the red message will display an error you must first address.

In a browser other than Chrome or Edge, Save downloads a copy. Move it into the `deploy` folder and replace the old file.

### Step 6: Send it to the robot

Connect the laptop to the robot and double-click **Send to Robot**. Wait for **SENT** to show. The robot program restarts, so this must be done while the robot is **disabled**.

If the robot code refuses to start afterwards, read the error in the Driver Station. 

At an event you can also switch fields on the dashboard with **Vision/Field Layout**. Change it in Vision Setup too, because the dashboard choice may be wiped after a restart. The robot sends the chosen layout to PhotonVision, which replaces any layout that was uploaded there by hand.

## 2. Check it on the robot

Everything relevant is under **Vision** in the dashboard (`SmartDashboard/Vision`).

> **Safety:** the spin test moves the robot. Clear the area, hover over disable/space bar, and drive cautuously.

### Test 1: Are the cameras connected?

Each camera has its own entry, such as `Vision/Intake`.

1. Check that `connected` is **true** for every camera.
2. Hold an AprilTag in front of each camera and check that its `hasTargets` turns **true**.

| Problem | Likely cause |
|---|---|
| `connected` is false | The name doesn't match PhotonVision, the camera is unplugged, or the coprocessor is off |
| `hasTargets` stays false | The image is dark or blurry, or the camera isn't using its AprilTag pipeline |

### Test 2: Spin in place

This test identifies incorrect measurements. Check **one camera at a time**.

1. Fix **one** tag upright on a wall or stand. Use only one tag, because two loose tags do not match their real field positions.
2. Mark the floor under the center of the robot with tape (or something that will not move), about 6 feet from the tag.
3. Open the **Vision/Field** widget. Each camera has its own icon, such as `Camera_Intake`, showing where that camera thinks the robot is.
4. Turn the robot slowly on the marked area while the camera can see the tag. The icon will disappear when the camera loses the tag. That is normal.
5. Move the robot straight back to about 10 feet from the tag, and check again.

**What we want:** the icon turns on the spot and faces the same way as the robot.

Work down this table and **fix the first problem that matches**. This is because the following issues are probably symptomatic of the initial ones. After each change, save, send it to the robot and test again.

| What you see | What to do in Vision Setup |
|---|---|
| Icon faces the wrong way by a fixed angle | Pick the camera. Next to **Dashboard icon is**, type how many degrees it is off, choose **turned too far left** or **right**, and press **Fix** |
| Icon moves in a circle instead of turning on the spot | Stop the robot and compare the icon with the robot's real position. Type how many inches it is off, choose **too far forward**, **back**, **left** or **right** (as seen from behind the robot), and press **Fix** |
| Icon still moves in a small circle, and the position is right | Measure **Tilts** and **Leans** again, and check Up or Down |

| What you see | What to do elsewhere |
|---|---|
| Position is good up close but gets worse farther away | Calibrate the camera again in PhotonVision (Step 2) |
| `hasTargets` is true but there is no icon | Move closer, view the tag slightly from the side, or check that the tag number is on this season's field |

The circle's radius is the size of the error: a 3-inch circle means a measurement is about 3 inches off. A very big circle usually means Left and Right, or In front and Behind, are swapped.

### Test 3: Cameras agree?

This test needs two cameras to see tags **at the exact same moment**. There are two ways to go about this:

- **The cameras' views overlap:** point both at the same tag.
- **The cameras point in different directions:** use a real or practice field. Each camera will see a different tag, and the tags must be in their exact field positions. Loose tags in a workshop will always fail this test.

Keep the robot **still**. Cameras take pictures at slight latency.

| Dashboard value | Good result |
|---|---|
| `Vision/CamerasCompared` | 2 or more |
| `Vision/CamerasAgree` | true |
| `Vision/MaxDisagreementInches` | 4 or less |
| `Vision/MaxDisagreementDeg` | 3 or less |

**If `CamerasCompared` is 0, there is no result yet.** `CamerasAgree` shows false then too, but nothing is wrong. Move the robot until two cameras see tags.

If the cameras disagree, repeat Test 2 for each one. On a field, also check that **Vision/Field Layout** matches the field you are on.

## 3. Before each event

- [ ] The field in Vision Setup matches the event's field (Welded or AndyMark), and it has been sent to the robot
- [ ] Every camera shows `connected` = true
- [ ] No camera has been bumped, moved or replaced since the last check
- [ ] Test 3 passes on the practice field

## 4. What the numbers in vision.json actually mean

Vision Setup takes care of this for you. You only need it if you edit `src/main/deploy/vision.json` by hand. Edit the one in the robot project (which is probably going to be biocore-2027); the copy in `vision-new` is an example for demonstration purposes..

Every camera position is measured from the robot's **origin**: the center of the drivetrain, at floor level. That point is (0, 0, 0) on the XYZ plane.

Stand behind the robot and look the same way it faces.

```
          TOP VIEW

        FRONT of robot
         +X, yaw 0°
             ^
             |
       +-----------+
       |           |
+Y <---|     O     |     O = origin (0, 0, 0),
left,  |           |         on the floor
yaw    +-----------+
+90°
         BACK of robot
           yaw 180°

   +Z (up) points out of the page, towards you.
   Turning left (counter-clockwise) is +yaw.
```

| Setting | Meaning | Positive | Negative |
|---|---|---|---|
| `forwardInches` (+X) | Distance ahead of the origin | Toward the front | Toward the back |
| `leftInches` (+Y) | Distance to the side of the origin | To your left | To your right |
| `upInches` (+Z) | Height of the lens above the floor | Always positive | Never |
| `yawDeg` | Which way the camera points, seen from above | Turned left | Turned right |
| `pitchDeg` | Camera tilted up or down | **Tilted down** | **Tilted up** |
| `rollDeg` | Camera tilted sideways | Clockwise, looking out through the lens | Counter-clockwise |

Common yaw values: **0** is straight ahead, **90** is left, **-90** is right, and **180** is straight back.

> **Keep in mind the pitch sign.** Most cameras tilt up to see tags, so their `pitchDeg` is negative. A camera tilted up 20° is `-20`.

WPILib calls this system North-West-Up (NWU).

`"field"` can be `"AUTO"`, `"WELDED"`, `"ANDYMARK"`, or a full WPILib name such as `"k2026RebuiltAndymark"`.

## 5. Reference links

- [WPILib coordinate system (NWU and rotations)](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html)
- [PhotonVision documentation home](https://docs.photonvision.org/en/latest/)
- [PhotonVision camera calibration](https://docs.photonvision.org/en/latest/docs/calibration/calibration.html)
- [PhotonVision MultiTag](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html)
- [PhotonVision AprilTags and PhotonPoseEstimator](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html)
- [WPILib AprilTagFields (season and Welded/AndyMark names)](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/apriltag/AprilTagFields.html)
- [WPILib Filesystem (the deploy folder)](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/Filesystem.html)

## Still to be written

we gotta add Hardware instructions (Orange Pi, cameras, power and wiring) which will be added once the parts are chosen.

## Note

Claude Opus 5.6 was used to create the robot diagram and formatting for this guide.
