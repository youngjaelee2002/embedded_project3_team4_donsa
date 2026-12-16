#pragma once
#include <stdint.h>

/* Board access for the Zybo PS. Everything is register level and short:
 * callable from any task, the ISR hooks below are called from interrupt context. */
unsigned hardware_setup(void);               /* GIC + PL peripherals, call from a task */
int  hardware_uart(unsigned link, const uint8_t *data, unsigned size);   /* 0 = Nucleo, 1 = Uno */
int  hardware_uart_read(unsigned link, uint8_t *byte);
void hardware_uart_service(unsigned link);
void hardware_dma_begin(unsigned video, void *buffer, unsigned bytes);
int  hardware_dma_finish(unsigned video, void *buffer, unsigned bytes);
void hardware_dma_abort(unsigned video);
int  hardware_dma_poll(unsigned video, void *buffer, unsigned bytes);   /* 1 done, 0 busy, -1 error */
void hardware_camera_request(uint32_t ctl);  /* pulse the capture request with these ctl bits */
int  hardware_camera_init(void);             /* SCCB: reset + QVGA YUV table, returns 1 if PID ok */
int  hardware_camera_reg(uint8_t reg, uint8_t val);   /* v4.2: one SCCB register write, 1 = ok */
int  hardware_camera_read(uint8_t reg, uint8_t *val); /* v5: one SCCB register read, 1 = ok */
int  hardware_camera_init2(int quality);      /* v4.3: init with (1) or without (0) the quality preset */
uint16_t hardware_gas(unsigned channel);     /* XADC VAUX channel, 12-bit */
uint32_t hardware_time(void);                /* 100 MHz free-running counter */
void hardware_alarm(unsigned on);            /* LD0 + PL latency stop */
uint32_t hardware_alarm_latency(void);       /* PL measured event-line -> alarm, 10 ns units */
void hardware_display_pixel(unsigned index, uint8_t value);   /* HDMI 80x60, 254/255 = overlay */
int  hardware_has_display(void);
void hardware_runtime_start(void);
uint32_t hardware_runtime_counter(void);

/* implemented in main.c */
void app_uart_isr(unsigned link);
void app_dma_isr(unsigned video);
void app_event_isr(void);
