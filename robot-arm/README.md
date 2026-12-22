# robot arm

5 axis robot arm I designed: yaw, shoulder, elbow, wrist pitch, wrist roll. NEMA 17 steppers on GT2 belts.

<img src="pictures/robot-arm.webp" width="700" alt="5 axis robot arm on a workbench">

## where things are

| File | What it is |
| --- | --- |
| [src/main.cpp](src/main.cpp) | main program: serial commands, homing |
| [src/config.h](src/config.h) | all the measurements, gear ratios, pins and limits |
| [src/Kinematics.h](src/Kinematics.h) | inverse kinematics and collision checks |
| [src/Joint.h](src/Joint.h) | runs one stepper motor |
| [src/Switches.h](src/Switches.h) | limit switches |
| [platformio.ini](platformio.ini) | build settings: `mega` = 5 axis, `mega_3dof` = 3 axis (no wrist) |
| [MotorSmoothMotionAllAtOnceTesting](MotorSmoothMotionAllAtOnceTesting) | separate Arduino sketch that moves all 5 motors together, out and back, to test them |

## how to use it

- **IK firmware:** open this folder in PlatformIO and upload. Send `H` to home, then `K x y z pitch roll` (mm, degrees) to move.
- **motor test:** open the `.ino` in the Arduino IDE, pick Arduino Mega and upload. It starts moving right away and repeats.

## pins (Arduino Mega)

Both programs use the same pins. To change them, edit `src/config.h` and the top of the `.ino`.

| Motor | Joint | Step pin | Direction pin |
| --- | --- | --- | --- |
| 1 | yaw | 5 | 6 |
| 2 | shoulder | 10 | 9 |
| 3 | elbow | 8 | 7 |
| 4 | wrist pitch | 26 | 27 |
| 5 | wrist roll | 28 | 29 |
