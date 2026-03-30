#include "sensorDataProcessing.h"
#include <stdio.h>
#include <math.h>
#include <cstring>
#include "pico/stdlib.h"
#include "target.h"
#include "globals.h"
#include "newDetection.h"


const uint8_t FRAME_HEADER_1 = 0xAA;
const uint8_t FRAME_HEADER_2 = 0xFF;
const uint8_t FRAME_HEADER_3 = 0x03;
const uint8_t FRAME_HEADER_4 = 0x00;
const uint8_t FRAME_FOOTER_1 = 0x55;
const uint8_t FRAME_FOOTER_2 = 0xCC;
const uint8_t FRAME_LENGTH   = 30;


const uint8_t MULTI_TARGET_CMD[] = {
    0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00, 0x04, 0x03, 0x02, 0x01
};

enum ParseState {
    WAIT_HEADER_AA,
    WAIT_HEADER_FF,
    WAIT_HEADER_03,
    WAIT_HEADER_00,
    READ_PAYLOAD
};

static ParseState current_state = WAIT_HEADER_AA;
static uint8_t frame_buffer[FRAME_LENGTH];
static uint8_t buffer_index = 0;
std::vector<std::unique_ptr<newDetection>> targetsThisFrame;



int16_t parse_radar_int16(uint8_t low, uint8_t high) {
    uint16_t raw = (uint16_t)((high << 8) | low);
    
    // RD03D: Top bit 0 = Negative, Top bit 1 = Positive
    bool is_negative = (raw & 0x8000);
    int16_t value = (raw & 0x7FFF);
    
    return is_negative ? -value : value;
}


void decode_frame(uint8_t *data) {
    targetsThisFrame.clear();
    uint32_t current_frame_time = GLOBAL_FRAME_CLOCK.fetch_add(1) + 1;

    for (int i = 0; i < 3; i++) {
        size_t base = 4 + (i * 8);

        int16_t x = parse_radar_int16(data[base], data[base+1]);
        int16_t y = parse_radar_int16(data[base+2], data[base+3]);
        int16_t speed = parse_radar_int16(data[base+4], data[base+5]);
        int16_t distResolution = parse_radar_int16(data[base+6], data[base+7]);

        if (speed == 0 && x == 0 && y == 0) continue;

        targetsThisFrame.emplace_back(std::make_unique<newDetection>(x, y, speed, distResolution, current_frame_time)); // emplace_back constructs the pointer directly in the vector
    }

    if (targetsThisFrame.size() == 0) {
        printf("No Person Detected\n");
    }
    
    tracker.removeStaleTargets(current_frame_time);
    tracker.findValidity(targetsThisFrame);
}


void process_byte(uint8_t byte) {
    switch (current_state) {
        case WAIT_HEADER_AA:
            if (byte == FRAME_HEADER_1) {
                buffer_index = 0;
                frame_buffer[buffer_index++] = byte;
                current_state = WAIT_HEADER_FF;
            }
            break;

        case WAIT_HEADER_FF:
            if (byte == FRAME_HEADER_2) {
                frame_buffer[buffer_index++] = byte;
                current_state = WAIT_HEADER_03;
            } else {
                current_state = WAIT_HEADER_AA;
                if (byte == FRAME_HEADER_1) process_byte(byte); 
            }
            break;

        case WAIT_HEADER_03:
            if (byte == FRAME_HEADER_3) {
                frame_buffer[buffer_index++] = byte;
                current_state = WAIT_HEADER_00;
            } else {
                current_state = WAIT_HEADER_AA;
                if (byte == FRAME_HEADER_1) process_byte(byte); 
            }
            break;

        case WAIT_HEADER_00:
            if (byte == FRAME_HEADER_4) {
                frame_buffer[buffer_index++] = byte;
                current_state = READ_PAYLOAD;
            } else {
                current_state = WAIT_HEADER_AA;
                if (byte == FRAME_HEADER_1) process_byte(byte); 
            }
            break;

        case READ_PAYLOAD:
            frame_buffer[buffer_index++] = byte;
            
            if (buffer_index >= FRAME_LENGTH) {
                if (frame_buffer[FRAME_LENGTH - 2] == FRAME_FOOTER_1 &&
                    frame_buffer[FRAME_LENGTH - 1] == FRAME_FOOTER_2) {
                    decode_frame(frame_buffer);
                } 
                current_state = WAIT_HEADER_AA;
                buffer_index = 0;
            }
            break;
    }
}