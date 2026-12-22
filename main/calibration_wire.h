#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 05 00 nonce:u32le p1:u8 p2:u8 -> CB status nonce:u32le p1:u8 p2:u8 */
static inline bool calibration_save_request(const uint8_t *data, size_t len, uint8_t ack[8],
        bool (*persist)(uint8_t, uint8_t), bool (*apply)(uint8_t, uint8_t))
{
    if (len != 8 || data[0] != 5 || data[1] != 0) return false;
    const uint8_t p1 = data[6], p2 = data[7];
    memcpy(ack, data, 8);
    ack[0] = 0xCB;
    if (p1 < 3 || p1 > 40 || p2 < 10 || p2 > 60 || p1 >= p2) ack[1] = 1;
    else if (!persist(p1, p2)) ack[1] = 2;
    else ack[1] = apply(p1, p2) ? 0 : 3;
    return true;
}
