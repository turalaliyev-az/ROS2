// See hover_link.h.
#include "hover_link.h"

#include <string.h>

uint8_t hl_crc8(const uint8_t *p, int n) {
    uint8_t c = 0;
    while (n-- > 0) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) { c = (uint8_t)((c & 0x80) ? (c << 1) ^ 0x07 : c << 1); }
    }
    return c;
}

int hl_build(uint8_t out[HL_MAX_FRAME], uint16_t id, const uint8_t *data, int len) {
    out[0] = HL_SYNC;
    out[1] = (uint8_t)id;
    out[2] = (uint8_t)(((id >> 8) & 7) | (len << 4));
    memcpy(&out[3], data, (size_t)len);
    out[3 + len] = hl_crc8(&out[1], len + 2);
    return len + 4;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

int hl_build_drive(uint8_t out[HL_MAX_FRAME], uint8_t mode, int16_t left, int16_t right, uint8_t seq, uint8_t ttl_10ms) {
    uint8_t d[8] = {mode, 0, 0, 0, 0, 0, seq, ttl_10ms};
    put16(&d[2], (uint16_t)left);
    put16(&d[4], (uint16_t)right);
    return hl_build(out, HL_ID_DRIVE, d, 8);
}

int hl_build_setup(uint8_t out[HL_MAX_FRAME], uint32_t circumference_01mm, uint8_t flags) {
    uint8_t d[8] = {0, 0, 0, 0, flags, 0, 0, 0};
    put16(&d[0], (uint16_t)circumference_01mm);
    put16(&d[2], (uint16_t)(circumference_01mm >> 16));
    return hl_build(out, HL_ID_SETUP, d, 8);
}

static void take(hl_parser_t *p, uint8_t n) {
    memmove(p->buf, p->buf + n, (size_t)(p->n - n));
    p->n = (uint8_t)(p->n - n);
}

void hl_push(hl_parser_t *p, uint8_t c) {
    if (p->n >= HL_MAX_FRAME) { take(p, 1); }   // only if frames were not taken in time
    p->buf[p->n++] = c;
}

bool hl_next(hl_parser_t *p, hl_frame_t *f) {
    while (p->n > 0) {
        if (p->buf[0] != HL_SYNC) { take(p, 1); continue; }
        if (p->n < 3) { return false; }
        uint8_t len = p->buf[2] >> 4;
        if (len > 8) { take(p, 1); continue; }
        if (p->n < len + 4) { return false; }
        if (hl_crc8(&p->buf[1], len + 2) != p->buf[3 + len]) {
            p->bad++;
            take(p, 1);
            continue;
        }
        f->id = (uint16_t)(p->buf[1] | ((p->buf[2] & 7) << 8));
        f->len = len;
        memcpy(f->data, &p->buf[3], len);
        take(p, (uint8_t)(len + 4));
        return true;
    }
    return false;
}

uint16_t hl_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
int16_t hl_i16(const uint8_t *p) { return (int16_t)hl_u16(p); }
int32_t hl_i32(const uint8_t *p) { return (int32_t)((uint32_t)hl_u16(p) | ((uint32_t)hl_u16(p + 2) << 16)); }
