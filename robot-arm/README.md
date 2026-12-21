# robot arm

5 axis robot arm I designed (yaw, shoulder, elbow, wrist pitch, wrist roll). arduino mega, nema 17s on gt2 belts.
inverse kinematics + homing + joint limits so it doesn't crash into itself.

same code runs the 3 axis version (no wrist): pick `mega` or `mega_3dof` in platformio.

all the measurements and limits are in `src/config.h`. send `H` to home, then `K x y z pitch roll` (mm, degrees) to move.
