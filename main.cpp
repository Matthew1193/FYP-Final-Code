#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "sensorDataProcessing.h"
#include "globals.h"
#include<memory>

int main() {
    stdio_init_all();
    
    gpio_init(PI_OUT_PIN);
    gpio_set_dir(PI_OUT_PIN, GPIO_OUT);
    
    // Initial blink
    gpio_put(PI_OUT_PIN, 1); sleep_ms(200);
    gpio_put(PI_OUT_PIN, 0); sleep_ms(200);

    sleep_ms(1000); 

    uart_init(UART_ID, BAUD_RATE); // set internal clock to 256000 baud rate
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    uart_set_fifo_enabled(UART_ID, true);

    printf("Sending Multi-Target Mode Command...\n");
    uart_write_blocking(UART_ID, MULTI_TARGET_CMD, 12);
    sleep_ms(200); 

    // Clear buffer
    while (uart_is_readable(UART_ID)) {
        uart_getc(UART_ID);
    }
    
    printf("Listening for data...\n");

    uint64_t last_blink = 0;
    bool led_state = false;

    while (true) {
        //printf("Waiting ....");
        while (uart_is_readable(UART_ID)) {
            uint8_t ch = uart_getc(UART_ID);
            process_byte(ch);
        }

        uint64_t now = time_us_64();
        tracker.updateTriggerTime(now);
    }
}