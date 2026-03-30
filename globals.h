#pragma once

#include "tracker.h"
#include "target.h"
#include <atomic>
#include <stdint.h>

extern std::atomic<uint32_t> GLOBAL_FRAME_CLOCK;

extern Tracker tracker;

#define UART_ID uart0
#define BAUD_RATE 256000
#define UART_TX_PIN 0
#define UART_RX_PIN 1
#define PI_OUT_PIN 2