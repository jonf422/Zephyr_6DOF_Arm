#ifndef ARM_PROTOCOL_H
#define ARM_PROTOCOL_H

#include <stdint.h>
#include <stdio.h>

//constants for arm protocol
#define FRAME_START_BYTE 0xAA
#define FRAME_LEN 6


enum button_bits {
    DPAD_LEFT = 0,
    DPAD_RIGHT = 1,
    DPAD_UP = 2,
    DPAD_DOWN = 3,
    BTN_X = 4,
    BTN_B = 5,
    BTN_Y = 6,
    BTN_A = 7,

    LT = 8,
    RT = 9,
    LB = 10,
    RB = 11
};

typedef struct {
    uint8_t count;
    uint16_t buttons;
} arm_protocol_t;

#define ARM_PROTOCOL_SIZE sizeof(arm_protocol_t)
#define ARM_SET_BUTTON_BIT(bit) (uint16_t)(1u << (bit))

uint16_t arm_frame_sum(arm_protocol_t *frame){
   return frame->count + frame->buttons;
}

void arm_frame_encode(arm_protocol_t *frame, uint8_t *out_buf){
    //calculate checksum
    uint16_t sum = arm_frame_sum(frame);

    //encode frame into out_buf
    out_buf[0] = FRAME_START_BYTE;
    out_buf[1] = frame->count;
    out_buf[2] = (uint8_t)(frame->buttons & 0xFF);
    out_buf[3] = (uint8_t)(frame->buttons >> 8);
    out_buf[4] = (uint8_t)(sum & 0xFF);
    out_buf[5] = (uint8_t)(sum >> 8);
}


#endif