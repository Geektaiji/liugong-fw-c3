#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "calibration_wire.h"

static int persistence;
static int application;
static uint8_t fail;
static bool persist(uint8_t p1, uint8_t p2) {
    assert(p1 == 13 && p2 == 38);
    ++persistence;
    return fail != 2;
}
static bool apply(uint8_t p1, uint8_t p2) {
    assert(p1 == 13 && p2 == 38);
    assert(persistence > application);
    ++application;
    return fail != 3;
}
int main(void) {
    uint8_t req[] = {5, 0, 0x12, 0x34, 0x56, 0x78, 13, 38};
    uint8_t ack[8];
    assert(!calibration_save_request(req, 7, ack, persist, apply));
    assert(calibration_save_request(req, sizeof(req), ack, persist, apply));
    assert(!memcmp(ack, (uint8_t[]){0xcb, 0, 0x12, 0x34, 0x56, 0x78, 13, 38}, 8));
    fail = 2;
    assert(calibration_save_request(req, sizeof(req), ack, persist, apply));
    assert(ack[1] == 2 && persistence == 2 && application == 1);
    fail = 3;
    assert(calibration_save_request(req, sizeof(req), ack, persist, apply));
    assert(ack[1] == 3 && persistence == 3 && application == 2);
    req[7] = 12;
    assert(calibration_save_request(req, sizeof(req), ack, persist, apply));
    assert(ack[1] == 1 && persistence == 3 && application == 2);
    puts("Calibration firmware wire tests passed");
}
