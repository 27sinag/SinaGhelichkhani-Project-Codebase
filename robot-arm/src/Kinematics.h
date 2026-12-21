#ifndef KINEMATICS_H
#define KINEMATICS_H

// forward + inverse kinematics for the arm (3 or 5 axes) plus the safety checks
// (joint limits, elbow fold, keep-out). just c++ and math.h, no arduino stuff in
// here so it compiles on a pc too.
//
// every number comes from config.h. angles in degrees, lengths in mm.
// joint arrays are always 5 long. with ARM_DOF 3 the wrist and roll just stay 0.

#include <math.h>

#include "config.h"

namespace kin {

const float kPi = 3.14159265358979f;
const float kDegToRad = kPi / 180.0f;
const float kRadToDeg = 180.0f / kPi;

struct Pose {
    float x, y, z;  // tool point, mm
    float pitch;    // tool axis angle above horizontal, deg (5 axis only)
    float roll;     // deg (5 axis only)
};

enum Result { OK = 0, OUT_OF_REACH, OUTSIDE_LIMITS, FOLDED_TOO_FAR, KEEP_OUT };

inline const char* resultText(const Result r) {
    switch (r) {
        case OK: return "ok";
        case OUT_OF_REACH: return "out of reach";
        case OUTSIDE_LIMITS: return "needs a joint past its limit";
        case FOLDED_TOO_FAR: return "elbow folded too far for this wrist angle";
        default: return "would hit the base or the table";
    }
}

// keeps an angle in (-180, 180]
inline float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

// the arm's own plane: once yaw is undone every pivot axis points along y, so the
// shoulder, elbow and wrist all move in the x-z plane. Chain = where the pivots
// are in that plane + the absolute angle of each link
struct Chain {
    float elbowX, elbowZ;    // elbow pivot
    float wristX, wristZ;    // wrist pitch pivot
    float forearmAngle;      // rad, forearm above horizontal
    float toolAngle;         // rad, tool axis above horizontal (same thing as tool pitch)
};

inline Chain chain(const float q[5]) {
    Chain c;
    // each link's angle stacks on top of the one before it
    const float s = q[SHOULDER] * kDegToRad;
    c.forearmAngle = s + q[ELBOW] * kDegToRad;
    c.toolAngle = c.forearmAngle + (ARM_DOF == 5 ? q[WRIST] * kDegToRad : 0.0f);
    c.elbowX = SHOULDER_X + UPPER_ARM * cosf(s);
    c.elbowZ = SHOULDER_Z + UPPER_ARM * sinf(s);
    c.wristX = c.elbowX + FOREARM * cosf(c.forearmAngle);
    c.wristZ = c.elbowZ + FOREARM * sinf(c.forearmAngle);
    return c;
}

// forward kinematics: joint angles -> tool point + tool direction
inline Pose forward(const float q[5]) {
    const Chain c = chain(q);
    const float t = c.toolAngle;
    // tool point in the arm plane (x forward, y sideways, z up)
    const float px = c.wristX + TOOL_FORWARD * cosf(t) - TOOL_UP * sinf(t);
    const float pz = c.wristZ + TOOL_FORWARD * sinf(t) + TOOL_UP * cosf(t);
    const float py = TOOL_SIDE;
    // now spin the whole plane around by yaw
    const float yaw = q[YAW] * kDegToRad;
    Pose p;
    p.x = px * cosf(yaw) - py * sinf(yaw);
    p.y = px * sinf(yaw) + py * cosf(yaw);
    p.z = pz;
    p.pitch = (ARM_DOF == 5) ? wrap180(t * kRadToDeg) : 0.0f;
    p.roll = (ARM_DOF == 5) ? q[ROLL] : 0.0f;
    return p;
}

// safety checks

// 0.01 deg of slack so rounding right at a limit doesn't count as past it
inline bool withinLimits(const float q[5]) {
    for (int i = 0; i < kJointCount; ++i) {
        if (q[i] < LIMIT_MIN[i] - 0.01f || q[i] > LIMIT_MAX[i] + 0.01f) return false;
    }
    return true;
}

// how far the elbow is allowed to fold at this wrist angle (ELBOW_FOLD_LIMIT in config.h)
// with 3 axes there's no wrist so it's just the normal elbow limit
inline float elbowFoldLimit(const float wrist) {
    if (ARM_DOF != 5) return LIMIT_MIN[ELBOW];
    // which wrist band we're in, clamped to the ends of the table
    int band = static_cast<int>(floorf((wrist - ELBOW_FOLD_WRIST_START) / ELBOW_FOLD_WRIST_STEP));
    if (band < 0) band = 0;
    if (band >= ELBOW_FOLD_COUNT) band = ELBOW_FOLD_COUNT - 1;
    float limit = ELBOW_FOLD_LIMIT[band];
    // sitting right on a band edge: use whichever of the two bands is stricter
    const float edge = ELBOW_FOLD_WRIST_START + band * ELBOW_FOLD_WRIST_STEP;
    if (band > 0 && wrist - edge < 0.001f) limit = fmaxf(limit, ELBOW_FOLD_LIMIT[band - 1]);
    return limit;
}

inline bool elbowFoldOk(const float q[5]) {
    return q[ELBOW] >= elbowFoldLimit(q[WRIST]) - 0.01f;
}

// a guard box seen from the side is a rectangle in the arm's x-z plane. this checks
// exactly whether that rectangle pokes into the region {x < X and z < Z}.
// separating axis test: they only miss each other if some direction separates them
//   cx/cz = the rectangle's 4 corners, (ca, sa) = direction of its long side
inline bool rectReaches(const float cx[4], const float cz[4], const float ca, const float sa,
                        const float X, const float Z) {
    // directions to try: x, z, and the rectangle's two sides, both ways each
    const float nx[6] = {1.0f, 0.0f, ca, -ca, -sa, sa};
    const float nz[6] = {0.0f, 1.0f, sa, -sa, ca, -ca};
    for (int a = 0; a < 6; ++a) {
        if (nx[a] < 0.0f || nz[a] < 0.0f) continue;  // region goes on forever that way, can't separate
        float rectMin = 1e9f;
        for (int k = 0; k < 4; ++k) rectMin = fminf(rectMin, nx[a] * cx[k] + nz[a] * cz[k]);
        if (rectMin >= nx[a] * X + nz[a] * Z) return false;  // separated, no hit
    }
    return true;
}

// true if none of the guard boxes reach the table, the turntable or the base.
// yaw doesn't matter here since the keep-out regions spin with the arm
inline bool keepOutClear(const float q[5]) {
    const Chain c = chain(q);
    const float cf = cosf(c.forearmAngle), sf = sinf(c.forearmAngle);
    const float ct = cosf(c.toolAngle), st = sinf(c.toolAngle);
    const float roll = (ARM_DOF == 5) ? q[ROLL] * kDegToRad : 0.0f;
    const float cr = cosf(roll), sr = sinf(roll);
    for (int b = 0; b < GUARD_BOX_COUNT; ++b) {
        const GuardBox& g = GUARD_BOXES[b];
        // forearm boxes hang off the elbow, wrist and tool boxes hang off the wrist pivot
        const bool onForearm = (g.link == ON_FOREARM);
        const float ox = onForearm ? c.elbowX : c.wristX;
        const float oz = onForearm ? c.elbowZ : c.wristZ;
        const float ca = onForearm ? cf : ct;
        const float sa = onForearm ? sf : st;
        float h0 = g.hMin, h1 = g.hMax;
        if (g.link == ON_TOOL) {
            // roll spins the tool box around the roll axis (v = TOOL_SIDE, h = TOOL_UP).
            // from the side the rolled box covers these heights:
            const float dv0 = g.vMin - TOOL_SIDE, dv1 = g.vMax - TOOL_SIDE;
            const float dh0 = g.hMin - TOOL_UP, dh1 = g.hMax - TOOL_UP;
            h0 = TOOL_UP + fminf(dv0 * sr, dv1 * sr) + fminf(dh0 * cr, dh1 * cr);
            h1 = TOOL_UP + fmaxf(dv0 * sr, dv1 * sr) + fmaxf(dh0 * cr, dh1 * cr);
        }
        const float us[4] = {g.uMin, g.uMax, g.uMax, g.uMin};
        const float hs[4] = {h0, h0, h1, h1};
        float cx[4], cz[4];
        float lowest = 1e9f;
        for (int k = 0; k < 4; ++k) {
            cx[k] = ox + us[k] * ca - hs[k] * sa;
            cz[k] = oz + us[k] * sa + hs[k] * ca;
            lowest = fminf(lowest, cz[k]);
        }
        // table is just a flat floor so only the lowest corner matters
        if (lowest < KEEPOUT_TABLE_Z) return false;
        if (rectReaches(cx, cz, ca, sa, KEEPOUT_TURNTABLE_X, KEEPOUT_TURNTABLE_Z)) return false;
        if (rectReaches(cx, cz, ca, sa, KEEPOUT_BASE_X, KEEPOUT_BASE_Z)) return false;
    }
    return true;
}

// runs every check in order and returns the first one that fails
inline Result check(const float q[5]) {
    if (!withinLimits(q)) return OUTSIDE_LIMITS;
    if (!elbowFoldOk(q)) return FOLDED_TOO_FAR;
    if (!keepOutClear(q)) return KEEP_OUT;
    return OK;
}

// pick whichever copy of the angle (a, a+360, a-360) is inside the limits and closest to `near`.
// only matters for joints whose limits go past +-180
inline float nearestInLimits(const float a, const float near, const int joint) {
    float best = a;
    float bestCost = 1e9f;
    for (int k = -1; k <= 1; ++k) {
        const float c = a + 360.0f * k;
        if (c < LIMIT_MIN[joint] - 0.01f || c > LIMIT_MAX[joint] + 0.01f) continue;
        const float cost = fabsf(c - near);
        if (cost < bestCost) {
            bestCost = cost;
            best = c;
        }
    }
    return best;
}

// ik with the tool pitch given (in radians here, not degrees!)
// up to 4 answers: reaching forward or back over the base, each with the elbow bent
// either way. both bends get tried since one of them is often blocked by a limit or
// the keep-out when the other one is fine. anything that fails check() gets thrown
// out, then it keeps the one closest to the current joint angles so the arm doesn't
// suddenly flip around. if nothing passes it returns the most specific reason it saw.
//   elbow: 0 = any, +1 = elbow bent back (elbow angle > 0), -1 = bent forward (< 0, like the CAD)
// idle (optional) gets called between answers so the motors keep stepping while this runs
inline Result inverseAtPitch(const Pose& target, const float pitch, const float current[5],
                             float out[5], const int elbow = 0, void (*idle)() = nullptr) {
    const float radial2 = target.x * target.x + target.y * target.y;
    const float side2 = TOOL_SIDE * TOOL_SIDE;
    // closer to the yaw axis than the tool's sideways offset = can't reach (1 mm^2 slack for rounding)
    if (radial2 < side2 - 1.0f) return OUT_OF_REACH;
    // how far forward the tool point sits in the arm plane once the side offset is taken out
    const float forwardReach = sqrtf(fmaxf(radial2 - side2, 0.0f));

    Result worst = OUT_OF_REACH;
    float bestCost = 1e9f;
    for (int branch = 0; branch < 2; ++branch) {
        // tool point in the arm plane: px forward (negative = reaching back over the base)
        const float px = branch == 0 ? forwardReach : -forwardReach;
        // undo yaw. the second atan2 accounts for the tool sitting TOOL_SIDE (21 mm) off to the side
        const float yaw = atan2f(target.y, target.x) - atan2f(TOOL_SIDE, px);
        // wrist pivot = tool point minus the tool offset rotated by the pitch
        const float wx = px - (TOOL_FORWARD * cosf(pitch) - TOOL_UP * sinf(pitch));
        const float wz = target.z - (TOOL_FORWARD * sinf(pitch) + TOOL_UP * cosf(pitch));
        const float dx = wx - SHOULDER_X;
        const float dz = wz - SHOULDER_Z;
        const float d2 = dx * dx + dz * dz;
        // law of cosines for the elbow
        float cosElbow = (d2 - UPPER_ARM * UPPER_ARM - FOREARM * FOREARM) / (2.0f * UPPER_ARM * FOREARM);
        if (cosElbow < -1.0001f || cosElbow > 1.0001f) continue;  // wrist point too far or too close, skip this branch
        if (cosElbow > 1.0f) cosElbow = 1.0f;  // float rounding can push this just past 1 when the arm is straight, so clamp it
        if (cosElbow < -1.0f) cosElbow = -1.0f;
        // bend = -1 and +1, the two ways the elbow can go
        for (int bend = -1; bend <= 1; bend += 2) {
            if (elbow != 0 && bend != elbow) continue;  // caller only wants one bend
            if (idle) idle();
            const float e = bend * acosf(cosElbow);
            // shoulder = angle to the wrist point minus the angle the elbow bend adds
            const float s = atan2f(dz, dx) - atan2f(FOREARM * sinf(e), UPPER_ARM + FOREARM * cosf(e));
            float q[5];
            q[YAW] = nearestInLimits(wrap180(yaw * kRadToDeg), current[YAW], YAW);
            q[SHOULDER] = wrap180(s * kRadToDeg);
            q[ELBOW] = wrap180(e * kRadToDeg);
            // wrist makes up the rest so shoulder + elbow + wrist = pitch
            q[WRIST] = (ARM_DOF == 5) ? wrap180((pitch - s - e) * kRadToDeg) : 0.0f;
            q[ROLL] = (ARM_DOF == 5) ? nearestInLimits(wrap180(target.roll), current[ROLL], ROLL) : 0.0f;
            const Result r = check(q);
            if (r != OK) {
                if (r > worst) worst = r;  // keep the most specific reason (later in the enum = more specific)
                continue;
            }
            // cost = total degrees all the joints have to move from where they are now
            float cost = 0.0f;
            for (int i = 0; i < kJointCount; ++i) cost += fabsf(q[i] - current[i]);
            if (cost < bestCost) {
                bestCost = cost;
                for (int i = 0; i < 5; ++i) out[i] = q[i];
            }
        }
    }
    // bestCost never moved off 1e9 = nothing passed
    return bestCost < 1e8f ? OK : worst;
}

// ik: tool point (and pitch + roll with 5 axes) -> joint angles
//   usePitch = false (5 axes): keep the pitch the arm has right now if that works, otherwise
//   find the nearest pitch that does (searched 2 degrees at a time). with 3 axes pitch and
//   roll are ignored.
//   if no pitch works at all it returns why the current pitch failed
inline Result inverse(const Pose& target, const bool usePitch, const float current[5],
                      float out[5], const int elbow = 0, void (*idle)() = nullptr) {
    if (ARM_DOF == 3 || usePitch) {
        return inverseAtPitch(target, target.pitch * kDegToRad, current, out, elbow, idle);
    }
    const float start = forward(current).pitch;
    Result first = OUT_OF_REACH;
    for (int step = 0; step <= 180; ++step) {
        // 0, +2, -2, +4, -4 ... deg away from the current pitch, out to +-180
        const float offset = (step % 2 ? 1.0f : -1.0f) * 2.0f * ((step + 1) / 2);
        const Result r = inverseAtPitch(target, (start + offset) * kDegToRad, current, out, elbow, idle);
        if (r == OK) return OK;
        if (step == 0) first = r;
    }
    return first;
}

}  // namespace kin

#endif  // KINEMATICS_H
