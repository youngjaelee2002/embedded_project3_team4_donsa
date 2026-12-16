#pragma once
#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ---- wiring (checked with the relay + sensor test on the real board) ----
 *  PA8 (D7) + PB5 (D4) relay IN (same signal)     PB4 (D5) fan button, to GND
 *  PB6 (D10) DS18B20 motor surface, 4.7k pull-up  PA1 (A1) DHT11 data
 *  PC0 (A5)  flame DO (EXTI0, 1 = flame)           PA0 (A0) flame analog (ADC1 ch0)
 *  PC1 (A4)  event line -> Zybo                    PA5 LD2 = relay state
 *  PA9/PA10  USART1 <-> Zybo 115200                PA2/PA3 USART2 = ST-Link debug 115200 */
#ifndef RELAY_ACTIVE_HIGH
#define RELAY_ACTIVE_HIGH 1          /* 0 if the relay module switches on LOW */
#endif
#ifndef FLAME_ACTIVE
#define FLAME_ACTIVE 1               /* DO level that means flame (HW-484: 1) */
#endif
#define FLAME_A0_DELTA 200           /* ADC change from the slow baseline that counts as flame */

void board_init(void);               /* clocks 64 MHz, GPIO, UARTs, ADC, DWT */
void board_start_irq(void);          /* EXTI0 (flame) + USART1 RX, from a task */
void board_relay(int on);
int  board_button(void);             /* 1 = pressed */
int  board_flame_do(void);
int  board_flame_adc(void);          /* 0..4095, -1 on timeout */
void board_event_line(int high);
void board_uart(unsigned port, const uint8_t *bytes, unsigned len);   /* 1 = Zybo, 2 = debug */
int  board_debug_getc(void);
int  board_motor_begin(void);        /* DS18B20 convert (750 ms) */
int  board_motor_read(int16_t *deci);
int  board_dht11(int16_t *temp_deci, int16_t *hum_deci);  /* 1 ok, 0 no answer, -1 checksum */
void app_uart_irq(uint8_t c);
void app_flame_irq(void);
