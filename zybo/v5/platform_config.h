#pragma once
/* Peripheral addresses and interrupt IDs. Names come from the generated xparameters.h
 * of the v3 hardware (block design instance names). */
#include "xparameters.h"

#ifndef DS_GPIO
#define DS_GPIO     XPAR_REGISTERS_BASEADDR   /* ch1 = camera ctl, ch2 = status */
#define DS_UART_N   XPAR_NUCLEO_BASEADDR
#define DS_UART_U   XPAR_UNO_BASEADDR
#define DS_DMA_A    XPAR_AUDIO_BASEADDR
#define DS_DMA_V    XPAR_VIDEO_BASEADDR
#define DS_IIC      XPAR_SCCB_BASEADDR
#define DS_XADC     XPAR_XADC_BASEADDR
#define DS_TIMER    XPAR_TIMEBASE_BASEADDR
#define DS_MONITOR  XPAR_MONITOR_BASEADDR     /* ch1 bit0 = alarm LED (LD0), ch2 = PL event latency */
#endif
#if defined(XPAR_DISPLAYCTL_BASEADDR) && !defined(DS_DISPLAY)
#define DS_DISPLAY  XPAR_DISPLAYCTL_BASEADDR  /* HDMI 80x60 frame buffer writer */
#endif

#ifndef DS_GIC_DIST
#if defined(XPAR_XSCUGIC_0_BASEADDR)
#define DS_GIC_DIST XPAR_XSCUGIC_0_BASEADDR
#else
#define DS_GIC_DIST XPAR_SCUGIC_DIST_BASEADDR
#endif
#endif

/* xlconcat In0..In5 -> IRQ_F2P[0..5] -> GIC IDs 61..66 */
#ifndef DS_IRQ_N
#define DS_IRQ_N     61
#define DS_IRQ_U     62
#define DS_IRQ_A     63
#define DS_IRQ_V     64
#define DS_IRQ_EVENT 65
#endif

/* camera ctl bits (registers GPIO ch1), see rtl/camera_axis.v */
#define CAM_CTL_REQUEST   0x01u
#define CAM_CTL_WR_HIGH   0x02u
#define CAM_CTL_Y_ODD     0x04u
#define CAM_CTL_SMALL     0x08u
#define CAM_CTL_AVG       0x10u
#define CAM_CTL_RCK(half) (((unsigned)(half) & 0xffu) << 8)
