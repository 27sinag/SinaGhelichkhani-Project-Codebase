#ifndef CONFIG_H
#define CONFIG_H

// -----------------------------------------------------------------------------
// all the arm numbers go here. everything is mm and degrees.
//
// most of it i measured off the onshape cad (step export of the assembly).
// some are from the old 3 axis code and a few are just guesses, those say so
// and say how to check them on the real arm.
// stops = the angle where two parts actually touch in the cad. soft limits are
// 3 deg inside that so it never slams into anything.
//
// frame is the same as the cad:
//   origin = yaw axis, on top of the wood board (bottom of the base)
//   +x = forward (where the arm points at yaw 0), +y = left, +z = up
// -----------------------------------------------------------------------------

// 5 = yaw, shoulder, elbow, wrist pitch, wrist roll
// 3 = yaw, shoulder, elbow only (no wrist). then the ik just moves the
//     wrist pitch axis at the end of the forearm
#ifndef ARM_DOF
#define ARM_DOF 5
#endif

#if ARM_DOF != 3 && ARM_DOF != 5
#error "ARM_DOF must be 3 or 5"
#endif

const int kJointCount = ARM_DOF;
enum JointId { YAW = 0, SHOULDER = 1, ELBOW = 2, WRIST = 3, ROLL = 4 };

// -----------------------------------------------------------------------------
// angle conventions (J, V, Z commands and telemetry all use these)
//   yaw      0 = pointing along +x, + = counter clockwise looking down from above
//   shoulder upper arm (shoulder pivot to elbow pivot) above horizontal.
//            0 = straight forward, 90 = straight up, 140 = leaning back
//   elbow    forearm (elbow pivot to wrist pivot) vs the upper arm.
//            0 = straight in line, -90 = bent forward like the cad, + = bends back
//   wrist    tool axis vs the forearm. 0 = in line, + = tool tips up
//   roll     around the tool axis, + = right hand rule about the tool's forward dir.
//            0 = how it is in the cad (long rods of the triad point left and up)
//   tool pitch (ik uses this) = shoulder + elbow + wrist = tool axis above horizontal
//
// the cad is posed at yaw 0, shoulder 90, elbow -90, wrist 0, roll 0
// -----------------------------------------------------------------------------

// ---- geometry (all from the cad) ----
// shoulder pivot (axis along y) is 74.5 mm in front of the yaw axis and 149 mm up
const float SHOULDER_X = 74.5f;   // bearing bore center of part 9 / part 6
const float SHOULDER_Z = 149.0f;
const float UPPER_ARM = 225.0f;   // shoulder pivot to elbow pivot. old code said 235, cad says 225
const float FOREARM = 175.0f;     // elbow pivot to wrist pitch pivot. old code said 180

// tool point (tcp) measured from the wrist pitch axis with the wrist straight
//   TOOL_FORWARD = along the forearm, TOOL_UP = square to it in the arm's plane,
//   TOOL_SIDE = sideways (+y). the roll axis goes through the tool point.
// tool point = where the 3 rods of the blue triad (part 59) cross, which is
// (305.5, 21.0, 429.5) in the cad pose. the long forward rod sticks out 50 mm more,
// if you want the tip of that instead just add 50 to TOOL_FORWARD
#if ARM_DOF == 5
const float TOOL_FORWARD = 56.0f;  // 305.5 - 249.5
const float TOOL_UP = 55.5f;       // 429.5 - 374.0 (roll axis sits above the wrist axis)
const float TOOL_SIDE = 21.0f;     // roll axis is 21 mm left of the arm's center plane
#else
const float TOOL_FORWARD = 0.0f;   // 3 axis: tool point is just the wrist pitch axis
const float TOOL_UP = 0.0f;
const float TOOL_SIDE = 0.0f;
#endif

// ---- motors and pulleys ----
const long MOTOR_STEPS_PER_REV = 200;  // 1.8 deg nema 17s (all five in the cad)
const long MICROSTEPS = 8;             // from old code = 1600 steps per motor rev. make sure this matches the driver jumpers

// joint pulley teeth / motor pulley teeth, all gt2 belt
//   yaw      cad has a "GT2 3mm 175 Tooth" pulley on the base and a 16t on the motor.
//            TODO check this on the real arm, old code said 250/16. easy test: send J0 90
//            and see if it actually turns a quarter turn
//   shoulder part 13 is 170 teeth (2 mm pitch), same as old code
//   elbow    part 18 is 152 teeth, same as old code
//   wrist    part 23 is 111 teeth
//   roll     part 28 is 103 teeth
//   motor pulleys for shoulder/elbow/wrist/roll aren't in the cad, using 16t like the old code
const float GEAR_RATIO[5] = {
    175.0f / 16.0f,  // yaw
    170.0f / 16.0f,  // shoulder
    152.0f / 16.0f,  // elbow
    111.0f / 16.0f,  // wrist (16t motor pulley is a guess)
    103.0f / 16.0f,  // roll  (16t motor pulley is a guess)
};

// ---- wiring ----
//                      yaw shoulder elbow wrist roll
const int STEP_PIN[5] = {5, 10, 8, 26, 28};  // yaw/shoulder/elbow from old code. wrist/roll are guesses, change to whatever you wired
const int DIR_PIN[5] = {6, 9, 7, 27, 29};
// flip DIR_SIGN to -1 if the joint goes backwards on a + command
// INVERT_DIR is for drivers where DIR is active low
const int DIR_SIGN[5] = {1, 1, 1, 1, 1};
const bool INVERT_DIR[5] = {false, false, false, false, false};

// ---- speed ----
// deg/s and deg/s^2. mega + accelstepper only does about 4000 steps/s total,
// so going way faster just makes the moves jerky
//   yaw 45 deg/s = 2190 steps/s, shoulder/elbow 30 deg/s = 1420 / 1270 steps/s
const float MAX_SPEED[5] = {45.0f, 30.0f, 30.0f, 60.0f, 90.0f};
const float ACCEL[5] = {90.0f, 60.0f, 60.0f, 120.0f, 180.0f};

// ---- joint limits (soft stops) ----
// firmware never sends a joint past these
//   shoulder: cad stop +139.6 = upper arm hits the turntable (part 6).
//             -31.3 = upper arm by itself hits the table. soft: 136.5 / -28
//   elbow:    cad stop +58.5 = wrist motor (on the forearm) hits the upper arm. soft 55.5
//             folding down, the forearm alone first touches the upper arm at -161.8
//             (the spacer, part 25) so -158.5 is the floor. with the wrist on, how far
//             it can fold depends on the wrist angle, see ELBOW_FOLD_LIMIT below
//   wrist:    tipping up, the tool rods hit the forearm at +82.5 when roll is around 80
//             (at roll 0 there's no stop). tipping down never hits at any roll.
//             soft +79.5. -135 is just so the wires don't get yanked.
//             NOTE if i change the tool the +82.5 changes too, have to redo it from the cad
//   yaw, roll: no hard stop in the cad. +-180 so the wires don't wind up
const float LIMIT_MIN[5] = {-180.0f, -28.0f, -158.5f, -135.0f, -180.0f};
const float LIMIT_MAX[5] = {180.0f, 136.5f, 55.5f, 79.5f, 180.0f};

// how far the elbow can fold depending on the wrist angle (5 axis only).
// when it folds, the wrist bracket or tool hits the upper arm or shoulder pulley first,
// and where depends on the wrist.
// worked out from the cad: checked first touch every 1 deg of wrist and 10 deg of roll,
// then each 5 deg wrist band below is the worst (shallowest) touch in that band at any
// roll, plus 3 deg. roll only changes it by 6 deg max so it's left out.
// ex: wrist straight (0) -> elbow can fold to -151. wrist tipped down to -130 -> only -128.5
// elbow angle has to be >= the value for whatever band the wrist is in
const float ELBOW_FOLD_WRIST_START = -135.0f;  // first band starts here
const float ELBOW_FOLD_WRIST_STEP = 5.0f;      // band width
const float ELBOW_FOLD_LIMIT[] = {
    -128.5f, -128.5f, -128.5f, -129.0f, -130.5f, -132.0f,  // wrist -135 to -105
    -134.0f, -136.5f, -138.5f, -141.0f, -144.0f, -147.0f,  // wrist -105 to -75
    -148.0f, -149.0f, -150.0f, -151.0f, -152.0f, -152.5f,  // wrist -75 to -45
    -151.0f, -150.0f, -149.5f, -149.5f, -149.5f, -149.0f,  // wrist -45 to -15
    -149.5f, -150.0f, -150.0f, -151.0f, -151.5f, -152.0f,  // wrist -15 to 15
    -152.0f, -151.5f, -151.0f, -151.0f, -151.0f, -151.0f,  // wrist 15 to 45
    -151.5f, -152.0f, -152.0f, -151.5f, -151.5f, -151.5f,  // wrist 45 to 75
    -151.5f,                                               // wrist 75 to 80
};
const int ELBOW_FOLD_COUNT = sizeof(ELBOW_FOLD_LIMIT) / sizeof(ELBOW_FOLD_LIMIT[0]);

// ---- keep out (don't hit the table or the arm's own base) ----
// checked on every ik answer, every A/J move (the whole path not just the end) and jogging.
// the guard boxes below (forearm, wrist, tool) can't go into:
//   the table:      z < KEEPOUT_TABLE_Z
//   the turntable:  x < KEEPOUT_TURNTABLE_X and z < KEEPOUT_TURNTABLE_Z
//   the base:       x < KEEPOUT_BASE_X and z < KEEPOUT_BASE_Z
// x and z are in the arm's own frame (x = forward along the arm) so these spin with yaw.
// thats correct for the turntable since it turns with the arm, and still safe for the
// base (which doesn't turn) bc its corners are 133 mm from the yaw axis every direction
// from the cad: turntable front x = 120 (part 6), tower top z = 184 (part 9), base corner
// radius 133, yaw pulley top z = 77. each one has about 10 mm extra on top.
// checked these against the full cad
const float KEEPOUT_TABLE_Z = 10.0f;
const float KEEPOUT_TURNTABLE_X = 130.0f;
const float KEEPOUT_TURNTABLE_Z = 195.0f;
const float KEEPOUT_BASE_X = 145.0f;
const float KEEPOUT_BASE_Z = 90.0f;

// guard boxes = bounding box of each part from the cad, in its link's own frame
//   u = along the link (forearm: from the elbow axis, wrist and tool: from the wrist axis)
//   v = sideways (+y), h = square to the link, "up" when the link points forward
// only u and h matter for keep out, v is just there so the boxes can be drawn
enum GuardLink { ON_FOREARM = 3, ON_WRIST = 4, ON_TOOL = 5 };
struct GuardBox {
    GuardLink link;
    float uMin, uMax, vMin, vMax, hMin, hMax;
};
const GuardBox GUARD_BOXES[] = {
    {ON_FOREARM, -39.5f, 209.5f, -51.0f, -24.0f, -40.0f, 89.0f},  // forearm plate (part 16)
    {ON_FOREARM, 26.5f, 79.5f, -78.0f, 7.0f, 26.0f, 80.0f},       // wrist motor (nema 17 #3)
#if ARM_DOF == 5
    {ON_WRIST, -34.5f, 34.5f, -39.0f, 47.0f, -45.0f, 80.0f},      // wrist bracket (part 24)
    {ON_WRIST, -35.5f, 35.5f, -67.0f, -39.0f, -35.0f, 35.0f},     // wrist pulley (part 23)
    {ON_WRIST, -51.5f, 33.5f, 0.0f, 46.0f, -42.0f, 0.0f},         // roll motor (nema 17 #2)
    {ON_TOOL, 1.5f, 105.5f, -7.0f, 71.0f, 28.0f, 105.0f},         // tool triad (part 59), at roll 0
#endif
};
const int GUARD_BOX_COUNT = sizeof(GUARD_BOXES) / sizeof(GUARD_BOXES[0]);

// ---- limit switches and homing ----
// switches are normally closed to gnd with INPUT_PULLUP, so open (HIGH) = pressed. -1 = no switch
// DON'T use D0/D1 (serial). old code had shoulder switch on D22, elbow on D23
//                           yaw shoulder elbow wrist roll
const int SWITCH_PIN[5] = {-1, 22, 23, -1, -1};
// which way each joint moves to find its switch (+1 / -1). from old code: shoulder goes
// "forward" (+, leaning back), elbow goes "reverse" (-, folding down)
const int HOME_DIR[5] = {0, +1, -1, 0, 0};
// angle the joint is at when the switch opens. these are guesses off the cad hard stops
//   shoulder: hard stop at 139.6, switch should open a bit before that
//   elbow:    wrist straight, the wrist bracket hits the shoulder pulley at -153.9.
//             old code guessed -170 which is PAST that stop. if the switch is still set
//             up for the old 3 axis arm move it, or the elbow stalls before it clicks
// TODO measure both on the real arm: after H send "J1 90" and "J2 -90", upper arm should
// be vertical and forearm level (phone level app works). add whatever error you see here
const float HOME_ANGLE[5] = {0.0f, 139.0f, -150.0f, 0.0f, 0.0f};
// joints with no switch just assume this angle at power on, so before turning it on
// point the arm forward with the wrist straight. "Z<i> <deg>" fixes it if it's off
const float POWER_ON_ANGLE[5] = {0.0f, 90.0f, -90.0f, 0.0f, 0.0f};
// where it goes after homing (inside all the limits and clear of the keep out)
const float PARK_ANGLE[5] = {0.0f, 130.0f, -125.0f, 0.0f, 0.0f};
const float HOME_SPEED = 8.0f;        // deg/s while looking for a switch
const float HOME_BACKOFF = 2.0f;      // deg to back off the switch after
const float HOME_MAX_TRAVEL = 300.0f; // deg, give up if no switch by then
const unsigned long HOME_TIMEOUT_MS = 60000UL;

#endif  // CONFIG_H
