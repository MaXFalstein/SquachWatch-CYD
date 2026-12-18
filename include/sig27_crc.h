// SquachWatch-CYD — CRC-16/CCITT-FALSE for the Signature 27 pod links.
//
// One polynomial for both framed protocols (the MSPM0L1306 telemetry
// frames and the Sailfish host handoff), so a capture tool and the
// firmware cannot drift apart. CRC-16/CCITT-FALSE: poly 0x1021, init
// 0xFFFF, no reflection, xorout 0. The check value of the ASCII string
// "123456789" is 0x29B1.
#pragma once
#include <stdint.h>
#include <stddef.h>

inline uint16_t sig27Crc16(const uint8_t* p, size_t n) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}
