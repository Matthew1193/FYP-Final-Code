#pragma once

#include <stdint.h>
#include <stddef.h>

extern const uint8_t MULTI_TARGET_CMD[12];
void process_byte(uint8_t byte);
