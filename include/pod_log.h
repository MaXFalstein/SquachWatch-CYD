// SquachWatch-CYD — capture bytes for the Signature 27 pod.
//
// The files the phone pulls are ordinary ones: a pcap Wireshark opens,
// a GPX track, a CSV of the same points, and a mesh log that is one
// line per message. Building those bytes does not need a card. The
// card, and the ring that keeps a frame off the SD call until the loop
// task, are in signature27_port.cpp.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace PodLog {

enum Kind : uint8_t {
    WIFI_PCAP = 0,
    BLE_PCAP  = 1,
    GNSS_GPX  = 2,
    GNSS_CSV  = 3,
    MESH_LOG  = 4,
};

// libpcap link types written into the file header.
static const uint32_t LINK_IEEE802_11 = 105;                 // raw 802.11
static const uint32_t LINK_BTLE_PHDR  = 256;                 // LE LL with PHDR

// Classic pcap global header, 24 bytes, little-endian, magic 0xA1B2C3D4.
size_t pcapFileHeader(uint8_t* dst, size_t cap, uint32_t linkType);
// One packet record: 16-byte header plus `len` bytes of data. 0 if it
// does not fit. origLen is the on-air length; it may be longer than len
// when the sniffer only forwarded a prefix.
size_t pcapPacket(uint8_t* dst, size_t cap, uint32_t sec, uint32_t usec,
                  const uint8_t* data, uint16_t len, uint16_t origLen);

// 10-byte LE LL pseudo-header (link type 256) plus the payload that
// follows it. Advertising access address 0x8E89BED6. `channel` is the
// BLE channel index (37, 38 or 39 when the sniffer knows; 37 if it does
// not). rssi is dBm.
size_t btlePhdr(uint8_t* dst, size_t cap, uint8_t channel, int8_t rssi,
                const uint8_t* payload, uint16_t len);

size_t gpxHeader(char* dst, size_t cap);
size_t gpxFooter(char* dst, size_t cap);
// lat7/lon7 are degrees times 1e7, the same units Gnss::Fix uses.
// epoch 0 omits the <time> element.
size_t gpxPoint(char* dst, size_t cap, int32_t lat7, int32_t lon7, int16_t altM, uint32_t epoch);

size_t csvHeader(char* dst, size_t cap);
size_t csvPoint(char* dst, size_t cap, int32_t lat7, int32_t lon7, int16_t altM, uint32_t epoch);

// One mesh line, newline included. Newlines inside sender or text become spaces.
size_t meshLine(char* dst, size_t cap, uint32_t epoch, int16_t rssi,
                const char* sender, const char* text);

// "YYYY-MM-DDTHH:MM:SSZ" into out[21] at least. Epoch 0 is the Unix epoch.
void epochToIso(uint32_t epoch, char* out, size_t n);

}  // namespace PodLog
