// Frames of the UART link between the ESP32 and the hoverboard main board
// (board/esc_f103/link_f103.c): plain C, no ESP-IDF, so the very same code
// runs in the firmware and in the host tests (test_host/).
//
//   0xA5 | ID[7:0] | ID[10:8] + (len << 4) | data[len] | CRC-8 (poly 0x07, over the bytes after 0xA5)
//   115200 8N1, 3.3 V, numbers little endian
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define HL_SYNC          0xA5
#define HL_MAX_FRAME     12

#define HL_ID_DRIVE      0x7C1    // ESP -> board
#define HL_ID_SETUP      0x7C2
#define HL_ID_ODOM       0x7C8    // board -> ESP, 50 Hz
#define HL_ID_STATE      0x7C9    // board -> ESP, 50 Hz, right after ODOM
#define HL_ID_INFO       0x7CA    // board -> ESP, 5 Hz
#define HL_ID_SETUP_ACK  0x7CB

// DRIVE mode
#define HL_MODE_OFF      0        // motors off, wheels free
#define HL_MODE_VOLTAGE  1        // +-1000 = the whole battery voltage; 0 = windings shorted (brakes)
#define HL_MODE_SPEED    2        // mm/s; 0 = the wheel holds its place

// SETUP flags
#define HL_LEFT_REVERSED   0x01
#define HL_RIGHT_REVERSED  0x02

// STATE flags
#define HL_ST_OUT_LEFT     0x01
#define HL_ST_OUT_RIGHT    0x02
#define HL_ST_TIMEOUT      0x04   // no DRIVE in time
#define HL_ST_HOT          0x08
#define HL_ST_ERR_LEFT     0x10
#define HL_ST_ERR_RIGHT    0x20
#define HL_ST_OWN_STOP     0x40   // the board stopped the wheels by itself
#define HL_ST_SETUP        0x80   // SETUP received since the board's power-up

// INFO error codes of a wheel
#define HL_ERR_HALL_LOW    1      // all hall signals 0 (sensor cable off)
#define HL_ERR_HALL_HIGH   2      // all hall signals 1
#define HL_ERR_BLOCKED     4      // driven hard and not turning

#define HL_BOARD_VERSION   2      // LINK_VERSION the ESP32 needs (brakes by itself when the link is lost)

typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} hl_frame_t;

typedef struct {
    uint8_t buf[HL_MAX_FRAME];
    uint8_t n;
    uint32_t bad;                 // frames with a bad checksum
} hl_parser_t;

uint8_t hl_crc8(const uint8_t *p, int n);
// Builds a frame, returns its length.
int hl_build(uint8_t out[HL_MAX_FRAME], uint16_t id, const uint8_t *data, int len);
int hl_build_drive(uint8_t out[HL_MAX_FRAME], uint8_t mode, int16_t left, int16_t right, uint8_t seq, uint8_t ttl_10ms);
int hl_build_setup(uint8_t out[HL_MAX_FRAME], uint32_t circumference_01mm, uint8_t flags);

// Feed one byte, then take frames until hl_next() returns false. A damaged
// frame costs only itself: its bytes are searched for the next start.
void hl_push(hl_parser_t *p, uint8_t c);
bool hl_next(hl_parser_t *p, hl_frame_t *f);

int16_t hl_i16(const uint8_t *p);
uint16_t hl_u16(const uint8_t *p);
int32_t hl_i32(const uint8_t *p);
