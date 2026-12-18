#include "tmag5273_knob.h"

namespace Tmag5273 {

int16_t wholeDegrees(uint16_t raw) {
    int16_t d = (int16_t)(raw >> 4);
    if (d < 0) d = 0;
    if (d > 359) d = 359;
    return d;
}

int16_t deltaDegrees(int16_t fromDeg, int16_t toDeg) {
    int16_t d = (int16_t)(toDeg - fromDeg);
    if (d > 180)  d = (int16_t)(d - 360);
    if (d < -180) d = (int16_t)(d + 360);
    return d;
}

int16_t stepsFromDelta(int16_t deltaDeg, int16_t stepDeg, int16_t* leftover) {
    if (stepDeg <= 0) {
        if (leftover) *leftover = deltaDeg;
        return 0;
    }
    int16_t steps = (int16_t)(deltaDeg / stepDeg);
    int16_t rem = (int16_t)(deltaDeg % stepDeg);
    if (leftover) *leftover = rem;
    return steps;
}

}  // namespace Tmag5273
