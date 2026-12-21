#ifndef JOINT_H
#define JOINT_H

// one joint = one stepper driver. everything in here is in joint degrees,
// gear ratio already baked in. accelstepper does the accel ramps for us

#include <AccelStepper.h>
#include <Arduino.h>

#include "config.h"

class Joint {
public:
    explicit Joint(const int index)
        : index_(index),
          stepsPerDeg_(MOTOR_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO[index] / 360.0f * DIR_SIGN[index]),
          stepper_(AccelStepper::DRIVER, STEP_PIN[index], DIR_PIN[index]) {}

    void begin() {
        stepper_.setPinsInverted(INVERT_DIR[index_], false, false);
        stepper_.setMinPulseWidth(3);
        setSpeedScale(1.0f);
        setAngle(POWER_ON_ANGLE[index_]);
    }

    // where the joint is
    float angle() { return stepper_.currentPosition() / stepsPerDeg_; }
    float targetAngle() { return stepper_.targetPosition() / stepsPerDeg_; }
    float speed() { return stepper_.speed() / stepsPerDeg_; }  // deg/s
    bool moving() { return stepper_.distanceToGo() != 0; }

    // "you are here" - used by homing and the Z command. this also stops the joint
    void setAngle(const float deg) { stepper_.setCurrentPosition(lroundf(deg * stepsPerDeg_)); }

    // moving
    // speedScale is 0..1, slows this joint down so all the joints finish at the same time
    void moveTo(const float deg, const float speedScale = 1.0f) {
        setSpeedScale(speedScale);
        stepper_.moveTo(lroundf(deg * stepsPerDeg_));
    }

    // spin at degPerSec until told to stop, or until it hits the soft limit
    // (it ramps down and stops there). 0 = stop
    void jog(const float degPerSec) {
        if (degPerSec == 0.0f) {
            stop();
            return;
        }
        const float s = fminf(fabsf(degPerSec) / MAX_SPEED[index_], 1.0f);
        moveTo(degPerSec > 0.0f ? LIMIT_MAX[index_] : LIMIT_MIN[index_], s);
    }

    // homing only: go slow in direction dir (+1 or -1) for up to HOME_MAX_TRAVEL deg.
    // soft limits are ignored here on purpose, the switch is past them
    void seek(const int dir) {
        stepper_.setAcceleration(fabsf(4.0f * HOME_SPEED * stepsPerDeg_));
        stepper_.setMaxSpeed(fabsf(HOME_SPEED * stepsPerDeg_));
        stepper_.moveTo(stepper_.currentPosition() + lroundf(dir * HOME_MAX_TRAVEL * stepsPerDeg_));
    }

    void stop() { stepper_.stop(); }  // ramps down then stops
    void stopNow() { stepper_.setCurrentPosition(stepper_.currentPosition()); }  // dead stop, no ramp

    // call this as fast as you can, it does at most one step per call
    void run() { stepper_.run(); }

private:
    void setSpeedScale(float s) {
        if (s < 0.02f) s = 0.02f;
        if (s > 1.0f) s = 1.0f;
        stepper_.setMaxSpeed(fabsf(MAX_SPEED[index_] * s * stepsPerDeg_));
        stepper_.setAcceleration(fabsf(ACCEL[index_] * s * stepsPerDeg_));
    }

    const int index_;
    const float stepsPerDeg_;  // goes negative when DIR_SIGN is -1, thats how the flip works
    AccelStepper stepper_;
};

#endif  // JOINT_H
