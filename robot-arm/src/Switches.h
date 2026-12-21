#ifndef SWITCHES_H
#define SWITCHES_H

// limit switches are wired normally-closed to GND with INPUT_PULLUP.
// closed = LOW = not pressed, open = HIGH = pressed.
// a snapped wire also reads as pressed, which is the safe way round

#include <Arduino.h>

#include "config.h"

namespace switches {

const unsigned long kDebounceMs = 15UL;

inline bool fitted(const int joint) { return SWITCH_PIN[joint] >= 0; }  // pin -1 in config = no switch on that joint

inline void begin() {
    for (int i = 0; i < kJointCount; ++i) {
        if (fitted(i)) pinMode(SWITCH_PIN[i], INPUT_PULLUP);
    }
}

// raw read, no debounce. only used in the homing loop where its moving slow anyway
inline bool pressedRaw(const int joint) {
    return fitted(joint) && digitalRead(SWITCH_PIN[joint]) == HIGH;
}

// debounced read, call it every loop or the timing gets weird
inline bool pressed(const int joint) {
    static bool stable[5] = {false, false, false, false, false};
    static bool last[5] = {false, false, false, false, false};
    static unsigned long changedMs[5] = {0, 0, 0, 0, 0};
    if (!fitted(joint)) return false;
    const bool raw = pressedRaw(joint);
    const unsigned long now = millis();
    if (raw != last[joint]) {
        last[joint] = raw;
        changedMs[joint] = now;
    }
    if (now - changedMs[joint] >= kDebounceMs) stable[joint] = raw;  // has to sit still for 15 ms before we believe it
    return stable[joint];
}

}  // namespace switches

#endif  // SWITCHES_H
