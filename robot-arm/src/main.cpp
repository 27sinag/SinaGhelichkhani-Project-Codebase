// sina arm firmware. 3 or 5 axes (set ARM_DOF in config.h), arduino mega, step/dir drivers
// close the serial monitor before uploading or the upload fails (port busy)
//
// serial cmds, 115200 baud, one per line. angles in deg, lengths in mm
//   K x y z [pitch [roll]] [u|d]  IK, move the tool point to x y z
//                                pitch = tool axis angle above horizontal. leave it out and
//                                it tries to keep the pitch it has now. roll only on 5 axes
//                                u = elbow bent back, d = elbow bent forward
//   A a0 a1 a2 [a3 a4]           every joint to these angles, all arrive at the same time
//                                (one angle per joint, so 3 or 5 numbers)
//   J<i> <deg>                   move one joint, ex "J1 90"
//   V<i> <deg/s>                 jog one joint, 0 stops it. stops on its own at the soft limit
//   S                            stop everything
//   H                            home: shoulder then elbow onto their switches, then park
//   Z<i> <deg>                   calibration, tells it "joint i is at <deg> right now"
//   F                            print tool pose         T  print everything
//   L                            print limits + setup    P  replies PONG
// joints: 0 yaw, 1 shoulder, 2 elbow, 3 wrist, 4 roll (3 axes = only 0..2)
// every move gets checked before it goes: joint limits, and that the forearm, wrist or
// tool never goes into the table, turntable or base anywhere along the path

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>

#include "Joint.h"
#include "Kinematics.h"
#include "Switches.h"
#include "config.h"

const char* const kJointNames[5] = {"yaw", "shoulder", "elbow", "wrist", "roll"};

#if ARM_DOF == 5
Joint joints[5] = {Joint(0), Joint(1), Joint(2), Joint(3), Joint(4)};
#else
Joint joints[3] = {Joint(0), Joint(1), Joint(2)};
#endif

bool homed = false;
bool switchWasPressed[5] = {false, false, false, false, false};
bool jogging[5] = {false, false, false, false, false};  // V turns these on, any other move clears them
unsigned long lastJogCheckMs = 0;

// helpers

// unused joints (3 axis build) just read 0
static void currentAngles(float q[5]) {
    for (int i = 0; i < 5; ++i) q[i] = (i < kJointCount) ? joints[i].angle() : 0.0f;
}

// call this inside long math loops so the motors dont stutter
static void runMotors() {
    for (int i = 0; i < kJointCount; ++i) joints[i].run();
}

static void stopAll() {
    for (int i = 0; i < kJointCount; ++i) joints[i].stop();
}

static void printPose() {
    float q[5];
    currentAngles(q);
    const kin::Pose p = kin::forward(q);
    Serial.print("FK x=");
    Serial.print(p.x, 1);
    Serial.print(" y=");
    Serial.print(p.y, 1);
    Serial.print(" z=");
    Serial.print(p.z, 1);
    Serial.print(" pitch=");
    Serial.print(p.pitch, 1);
    Serial.print(" roll=");
    Serial.println(p.roll, 1);
}

static void printJoint(const int i) {
    Serial.print("J");
    Serial.print(i);
    Serial.print(" ");
    Serial.print(kJointNames[i]);
    Serial.print(" target=");
    Serial.print(joints[i].targetAngle(), 2);
    Serial.print(" current=");
    Serial.print(joints[i].angle(), 2);
    Serial.print(" velocity=");
    Serial.println(joints[i].speed(), 2);
}

static void printSwitches() {
    Serial.print("LIM shoulder=");
    Serial.print(switches::pressed(SHOULDER) ? 1 : 0);
    Serial.print(" elbow=");
    Serial.println(switches::pressed(ELBOW) ? 1 : 0);
}

static void printTelemetry() {
    for (int i = 0; i < kJointCount; ++i) printJoint(i);
    printSwitches();
    printPose();
    Serial.print("HOMED ");
    Serial.println(homed ? 1 : 0);
}

static void printSetup() {
    Serial.print("ARM_DOF ");
    Serial.println(ARM_DOF);
    for (int i = 0; i < kJointCount; ++i) {
        Serial.print("SETUP ");
        Serial.print(kJointNames[i]);
        Serial.print(" min=");
        Serial.print(LIMIT_MIN[i], 1);
        Serial.print(" max=");
        Serial.print(LIMIT_MAX[i], 1);
        Serial.print(" ratio=");
        Serial.print(GEAR_RATIO[i], 4);
        Serial.print(" maxspeed=");
        Serial.println(MAX_SPEED[i], 1);
    }
}

// is the straight line in joint space from `from` to `to` clear?
// (moveTogether makes all joints arrive at once so the arm follows this line pretty closely)
// full check at the end pose, then every 2 deg along the way check the elbow fold
// and the keep-out. both ends can be fine and the middle still hits something
static kin::Result pathCheck(const float from[5], const float to[5]) {
    float longest = 0.0f;
    for (int i = 0; i < kJointCount; ++i) longest = fmaxf(longest, fabsf(to[i] - from[i]));
    const int steps = 1 + static_cast<int>(longest / 2.0f);
    const kin::Result end = kin::check(to);
    if (end != kin::OK) return end;
    for (int s = 1; s < steps; ++s) {
        float q[5];
        for (int i = 0; i < 5; ++i) q[i] = from[i] + (to[i] - from[i]) * s / steps;
        // plain joint limits cant be broken in the middle if both ends are inside, but these two can
        if (!kin::elbowFoldOk(q)) return kin::FOLDED_TOO_FAR;
        if (!kin::keepOutClear(q)) return kin::KEEP_OUT;
        runMotors();
    }
    return kin::OK;
}

// move all joints to target so they all get there at the same time.
// whichever joint needs the most time goes full speed, the rest get slowed down to match
// no checks in here, use safeMove unless you know what youre doing
static void moveTogether(const float target[5]) {
    for (int i = 0; i < kJointCount; ++i) jogging[i] = false;
    float longestTime = 0.0f;
    for (int i = 0; i < kJointCount; ++i) {
        longestTime = fmaxf(longestTime, fabsf(target[i] - joints[i].angle()) / MAX_SPEED[i]);
    }
    for (int i = 0; i < kJointCount; ++i) {
        const float t = fabsf(target[i] - joints[i].angle()) / MAX_SPEED[i];
        joints[i].moveTo(target[i], longestTime > 0.0f ? t / longestTime : 1.0f);
    }
}

// check first, then move. if it says no it prints why (ERR ...)
static bool safeMove(const float target[5], const char* what) {
    float now[5];
    currentAngles(now);
    const kin::Result r = pathCheck(now, target);
    if (r != kin::OK) {
        Serial.print("ERR ");
        Serial.print(what);
        Serial.print(": ");
        Serial.println(kin::resultText(r));
        return false;
    }
    moveTogether(target);
    return true;
}

// homing. this blocks, nothing else runs till its done
// shoulder first, then elbow, each onto its switch, then park
// if it times out or says no switch: check DIR_SIGN first (wrong way = drives away from
// the switch), then HOME_DIR, then the wiring
static bool homeJoint(const int j) {
    if (!switches::fitted(j) || HOME_DIR[j] == 0) return true;
    Joint& joint = joints[j];
    Serial.print("HOMING ");
    Serial.println(kJointNames[j]);

    // already sitting on the switch? back off it first (until it lets go, then 3 deg more)
    if (switches::pressedRaw(j)) {
        joint.seek(-HOME_DIR[j]);
        const unsigned long t0 = millis();
        while (switches::pressedRaw(j) && millis() - t0 < 10000UL) joint.run();
        joint.stopNow();
        const float off = joint.angle() - HOME_DIR[j] * 3.0f;
        joint.moveTo(off, HOME_SPEED / MAX_SPEED[j]);
        while (joint.moving()) joint.run();
    }

    joint.seek(HOME_DIR[j]);
    const unsigned long t0 = millis();
    bool found = false;
    while (millis() - t0 < HOME_TIMEOUT_MS) {
        joint.run();
        if (switches::pressedRaw(j)) {
            found = true;
            break;
        }
        if (!joint.moving()) break;  // went the whole HOME_MAX_TRAVEL and never clicked
    }
    joint.stopNow();
    if (!found) {
        Serial.print("ERR homing ");
        Serial.print(kJointNames[j]);
        Serial.println(": no switch (check wiring, HOME_DIR and DIR_SIGN)");
        return false;
    }
    joint.setAngle(HOME_ANGLE[j]);
    joint.moveTo(HOME_ANGLE[j] - HOME_DIR[j] * HOME_BACKOFF, HOME_SPEED / MAX_SPEED[j]);
    while (joint.moving()) joint.run();
    Serial.print("HOMING ");
    Serial.print(kJointNames[j]);
    Serial.print(" set to ");
    Serial.println(HOME_ANGLE[j], 1);
    return true;
}

static void home() {
    stopAll();
    for (int i = 0; i < kJointCount; ++i) {
        while (joints[i].moving()) joints[i].run();
    }
    if (!homeJoint(SHOULDER) || !homeJoint(ELBOW)) {
        Serial.println("HOMING failed");
        return;
    }
    homed = true;
    // park. skipping the checks on purpose here, right after homing the arm is
    // sitting just past the soft limits so the checks would refuse every move
    float park[5];
    for (int i = 0; i < 5; ++i) park[i] = PARK_ANGLE[i];
    for (int i = 0; i < kJointCount; ++i) {
        if (switches::fitted(i)) continue;
        park[i] = joints[i].angle();  // no switch on this joint = it stays put
    }
    moveTogether(park);
    Serial.println("HOMING done");
}

// stuff checked every loop

// if a switch clicks during normal running, dead stop that joint and re-zero it
// to HOME_ANGLE so the moves after are right again (it probably skipped steps)
static void watchSwitches() {
    for (int i = 0; i < kJointCount; ++i) {
        if (!switches::fitted(i)) continue;
        const bool now = switches::pressed(i);
        if (now && !switchWasPressed[i]) {
            joints[i].stopNow();
            joints[i].setAngle(HOME_ANGLE[i]);
            Serial.print("LIM hit ");
            Serial.print(kJointNames[i]);
            Serial.print(": set to ");
            Serial.println(HOME_ANGLE[i], 1);
        } else if (now) {
            // still held down: only let it move away from the switch
            const float toGo = joints[i].targetAngle() - joints[i].angle();
            if (toGo * HOME_DIR[i] > 0.0f) joints[i].stopNow();
        }
        switchWasPressed[i] = now;
    }
}

// jogging cant be checked ahead of time (no end point), so every 20 ms work out where
// each joint would end up if we said stop right now. if that pose folds the elbow too far
// or is in the keep-out, stop everything
static void watchJog() {
    if (millis() - lastJogCheckMs < 20UL) return;
    lastJogCheckMs = millis();
    float q[5];
    currentAngles(q);
    bool anyJog = false;
    for (int i = 0; i < kJointCount; ++i) {
        if (!jogging[i]) continue;
        if (!joints[i].moving()) {
            jogging[i] = false;
            continue;
        }
        anyJog = true;
        const float v = joints[i].speed();
        // stopping distance v^2/2a plus 1 deg extra. clamp to the plain limits since
        // the jog itself never goes past those anyway
        q[i] += v * fabsf(v) / (2.0f * ACCEL[i]) + (v > 0 ? 1.0f : -1.0f);
        q[i] = fminf(fmaxf(q[i], LIMIT_MIN[i]), LIMIT_MAX[i]);
    }
    if (!anyJog) return;
    if (!kin::elbowFoldOk(q)) {
        stopAll();
        Serial.println("ERR stopped: elbow folded too far for this wrist angle");
    } else if (!kin::keepOutClear(q)) {
        stopAll();
        Serial.println("ERR stopped: about to hit the base or the table");
    }
}

// commands

// reads up to maxCount numbers, rest points at whatever text is left (like the u/d on K)
static int readNumbers(char* text, float* values, const int maxCount, char** rest) {
    int n = 0;
    char* cursor = text;
    while (n < maxCount) {
        char* end = nullptr;
        const double v = strtod(cursor, &end);
        if (end == cursor) break;
        values[n++] = static_cast<float>(v);
        cursor = end;
    }
    while (*cursor == ' ') ++cursor;
    if (rest) *rest = cursor;
    return n;
}

static void commandK(char* args) {
    float v[5];
    char* rest = nullptr;
    const int n = readNumbers(args, v, ARM_DOF == 5 ? 5 : 3, &rest);
    if (n < 3) {
        Serial.println("ERR expected K x y z [pitch [roll]] [u|d]");
        return;
    }
    const int elbow = (*rest == 'u' || *rest == 'U') ? 1 : ((*rest == 'd' || *rest == 'D') ? -1 : 0);
    float now[5], q[5];
    currentAngles(now);
    kin::Pose target = kin::forward(now);  // start from where we are so pitch/roll stay the same if not given
    target.x = v[0];
    target.y = v[1];
    target.z = v[2];
    if (n >= 4) target.pitch = v[3];
    if (n >= 5) target.roll = v[4];
    const kin::Result r = kin::inverse(target, n >= 4, now, q, elbow, runMotors);
    if (r != kin::OK) {
        Serial.print("ERR IK: ");
        Serial.println(kin::resultText(r));
        return;
    }
    if (!safeMove(q, "IK")) return;
    Serial.print("IK");
    for (int i = 0; i < kJointCount; ++i) {
        Serial.print(" ");
        Serial.print(kJointNames[i]);
        Serial.print("=");
        Serial.print(q[i], 2);
    }
    Serial.println();
}

static void handleCommand(char* line) {
    while (isspace(static_cast<unsigned char>(*line))) ++line;
    if (*line == '\0') return;
    const char c = static_cast<char>(toupper(static_cast<unsigned char>(*line)));
    char* args = line + 1;

    switch (c) {
        case 'K': commandK(args); return;
        case 'F': printPose(); return;
        case 'T': printTelemetry(); return;
        case 'L': printSetup(); return;
        case 'P': Serial.println("PONG"); return;
        case 'S': stopAll(); Serial.println("STOP"); return;
        case 'H': home(); printTelemetry(); return;
        case 'A': {
            float v[5];
            const int n = readNumbers(args, v, kJointCount, nullptr);
            if (n != kJointCount) {
                Serial.println("ERR expected one angle per joint");
                return;
            }
            float q[5] = {0, 0, 0, 0, 0};
            for (int i = 0; i < kJointCount; ++i) q[i] = v[i];
            safeMove(q, "A");
            return;
        }
        case 'J':
        case 'V':
        case 'Z': {
            char* end = nullptr;
            const long i = strtol(args, &end, 10);
            if (end == args || i < 0 || i >= kJointCount) {
                Serial.println("ERR joint number 0..4 (0..2 with 3 axes)");
                return;
            }
            float value;
            if (readNumbers(end, &value, 1, nullptr) != 1) {
                Serial.println("ERR missing value");
                return;
            }
            if (c == 'V') {
                joints[i].jog(value);
                jogging[i] = (value != 0.0f);
            } else if (c == 'Z') {
                joints[i].setAngle(value);
            } else {
                float q[5];
                currentAngles(q);
                q[i] = value;
                safeMove(q, "J");
            }
            printJoint(static_cast<int>(i));
            return;
        }
        default:
            Serial.println("ERR commands: K A J V S H Z F T L P");
    }
}

static void pollSerial() {
    static char buffer[96];
    static size_t length = 0;
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r') continue;
        if (ch == '\n') {
            buffer[length] = '\0';
            handleCommand(buffer);
            length = 0;
        } else if (length < sizeof(buffer) - 1) {
            buffer[length++] = ch;
        } else {
            length = 0;
            Serial.println("ERR command too long");
        }
    }
}

void setup() {
    Serial.begin(115200);
    switches::begin();
    for (int i = 0; i < kJointCount; ++i) joints[i].begin();
    Serial.print("READY ");
    Serial.print(ARM_DOF);
    Serial.println(" axes (not homed: send H)");
}

void loop() {
    pollSerial();
    watchSwitches();
    watchJog();
    for (int i = 0; i < kJointCount; ++i) joints[i].run();
}
