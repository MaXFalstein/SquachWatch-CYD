// SquachWatch-CYD — TMAG5273 rotary knob, the arithmetic half.
//
// The TMAG5273 is a 3D Hall sensor. With angle enabled on X and Y it
// writes ANGLE_RESULT (registers 0x19, 0x1A) as a 16-bit value: degrees
// times 16, so the low 4 bits are 1/16 degree. wholeDegrees() is what a
// knob UI wants. deltaDegrees() is the short way around the circle, so
// a turn from 350 to 10 is +20 and not -340.
//
// The I2C program (device id, the two config bytes, the read) is in
// signature27_port.cpp. It is a bring-up sequence from the register map,
// not a capture off this board.
#pragma once
#include <stdint.h>

namespace Tmag5273 {

static const uint8_t REG_SENSOR_CONFIG_1 = 0x02;
static const uint8_t REG_SENSOR_CONFIG_2 = 0x03;
static const uint8_t REG_DEVICE_ID       = 0x0D;
static const uint8_t REG_ANGLE_MSB       = 0x19;
static const uint8_t REG_ANGLE_LSB       = 0x1A;

// DEVICE_ID reset value in the TMAG5273 register map. A read that is not
// this leaves the knob idle.
static const uint8_t DEVICE_ID_VALUE = 0x01;

// SENSOR_CONFIG_1: MAG_CH_EN in bits 7:4, 0x3 = X and Y. SENSOR_CONFIG_2:
// ANGLE_EN in bits 3:2, 0x1 = X then Y. Both from the register map
// (SLYS047). Not confirmed on the pod.
static const uint8_t CFG1_XY     = 0x30;
static const uint8_t CFG2_ANGLE_XY = 0x04;

// 0..359. A raw value that lands on or past 360 is clamped; the part
// itself stops at 359 and 15/16.
int16_t wholeDegrees(uint16_t raw);
// Shortest turn, -180..180. Both arguments are whole degrees.
int16_t deltaDegrees(int16_t fromDeg, int16_t toDeg);
// How many detent steps that turn is, at `stepDeg` degrees per step
// (a 12-step knob is 30). The remainder stays in `fromDeg` via the
// returned leftover so a slow turn still adds up. leftover may be null.
int16_t stepsFromDelta(int16_t deltaDeg, int16_t stepDeg, int16_t* leftover);

}  // namespace Tmag5273
