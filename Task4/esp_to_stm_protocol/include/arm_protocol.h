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


static inline void arm_frame_encode(arm_protocol_t *frame, uint8_t *out_buf){

    //encode frame into out_buf
    out_buf[0] = FRAME_START_BYTE; //0xAA
    out_buf[1] = frame->count;
    out_buf[2] = (uint8_t)(frame->buttons & 0xFF);
    out_buf[3] = (uint8_t)(frame->buttons >> 8);

    //calculate checksum
    uint16_t sum = (uint16_t)(out_buf[1] + out_buf[2] + out_buf[3]);
    out_buf[4] = (uint8_t)(sum & 0xFF);
    out_buf[5] = (uint8_t)(sum >> 8);
}

static inline int arm_frame_decode(uint8_t *in_buf, arm_protocol_t *frame){
    //decode frame from in_buf
    if (in_buf[0] != FRAME_START_BYTE) { //check start byte
        return -1;
    }

    uint16_t rx_sum = (uint16_t)in_buf[4] | ((uint16_t)in_buf[5] << 8);
    uint16_t calc   = (uint16_t)(in_buf[1] + in_buf[2] + in_buf[3]);
    //check checksum
    if (rx_sum != calc) { 
        return -1;
    }

    //pack decoded frame
    frame->count = in_buf[1];
    frame->buttons = (uint16_t)in_buf[2] | ((uint16_t)in_buf[3] << 8);
    return 0;
}

#endif