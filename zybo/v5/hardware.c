#include "hardware.h"
#include "platform_config.h"
#include "config.h"                     /* v4.4: CAM_QUALITY_DEFAULT */
#include "xil_io.h"
#include "xil_cache.h"
#include "xscugic.h"
#include "xiic_l.h"
#include "sleep.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#define UART_RX 0
#define UART_TX 4
#define UART_STATUS 8
#define UART_CTRL 12
#define S2MM 0x30
#define OV7670_ADDR 0x21

/* B2 freeze bisection: written by xsdb (run_test.tcl) before the CPU starts.
 * In .data so the C start-up .bss clear does not wipe it. 0 = normal build behaviour.
 * bit0 Nucleo UART, bit1 Uno UART, bit2 camera (SCCB + video DMA IRQ), bit3 XADC, bit4 event IRQ,
 * bit5 run-time stats from the tick (no AXI timer reads), bit6 audio DMA IRQ not installed,
 * bit7 alarm GPIO (MONITOR) untouched */
volatile uint32_t g_testOff __attribute__((section(".data"))) = 0;
static int link_off(unsigned link) { return (g_testOff >> (link ? 1 : 0)) & 1u; }

static uint32_t dma_base(unsigned video) { return video ? DS_DMA_V : DS_DMA_A; }
static uint32_t uart_base(unsigned link) { return link ? DS_UART_U : DS_UART_N; }

/* ---------------------------------------------------------------- UART Lite TX ring */
enum { TX_CAPACITY = 128 };
typedef struct { uint8_t data[TX_CAPACITY]; uint8_t read, write; } TxBuffer;
static TxBuffer tx_buffers[2];

void hardware_uart_service(unsigned link)
{
    if (link_off(link)) return;
    TxBuffer *q = &tx_buffers[link];
    uint32_t base = uart_base(link);
    for (unsigned i = 0; i < 16 && q->read != q->write; ++i) {
        if (Xil_In32(base + UART_STATUS) & 8u) break;          /* TX FIFO full */
        Xil_Out32(base + UART_TX, q->data[q->read]);
        q->read = (uint8_t)((q->read + 1) & (TX_CAPACITY - 1));
    }
}

int hardware_uart(unsigned link, const uint8_t *p, unsigned n)
{
    if (n == 0 || n >= TX_CAPACITY) return 0;
    if (link_off(link)) return 1;                 /* B2: link disabled, drop silently */
    taskENTER_CRITICAL();
    TxBuffer *q = &tx_buffers[link];
    unsigned space = (unsigned)(q->read - q->write - 1) & (TX_CAPACITY - 1);
    if (n <= space) {
        for (unsigned i = 0; i < n; ++i) {
            q->data[q->write] = p[i];
            q->write = (uint8_t)((q->write + 1) & (TX_CAPACITY - 1));
        }
        hardware_uart_service(link);
    }
    taskEXIT_CRITICAL();
    return n <= space;
}

int hardware_uart_read(unsigned link, uint8_t *b)
{
    if (link_off(link)) return 0;
    uint32_t base = uart_base(link);
    if (!(Xil_In32(base + UART_STATUS) & 1u)) return 0;
    *b = (uint8_t)Xil_In32(base + UART_RX);
    return 1;
}

/* ---------------------------------------------------------------- interrupts */
static void uart_irq(void *p)
{
    unsigned link = (unsigned)(uintptr_t)p;
    app_uart_isr(link);
    hardware_uart_service(link);       /* keep the TX FIFO fed (TX-empty also interrupts) */
}
static void dma_irq(void *p)
{
    unsigned video = (unsigned)(uintptr_t)p;
    uint32_t base = dma_base(video);
    uint32_t flags = Xil_In32(base + S2MM + 4) & 0x7000u;
    Xil_Out32(base + S2MM + 4, flags);
    if (flags) app_dma_isr(video);
}
static void evt_irq(void *p) { (void)p; app_event_isr(); }

static void start_timer(unsigned offset)
{
    Xil_Out32(DS_TIMER + offset + 4, 0);      /* TLR = 0 */
    Xil_Out32(DS_TIMER + offset, 0x20);       /* LOAD */
    Xil_Out32(DS_TIMER + offset, 0x90);       /* ENT | ARHT, count up */
}

unsigned hardware_setup(void)
{
    static const uint8_t irq[] = {DS_IRQ_N, DS_IRQ_U, DS_IRQ_A, DS_IRQ_V, DS_IRQ_EVENT};
    static const uint8_t trigger[] = {3, 3, 1, 1, 3};          /* rising edge / level high */
    static const uintptr_t arg[] = {0, 1, 0, 1, 0};
    static const uint8_t offBit[] = {0, 1, 6, 2, 4};            /* g_testOff bit per IRQ, 0xff = always on */
    XInterruptHandler handlers[] = {uart_irq, uart_irq, dma_irq, dma_irq, evt_irq};
    Xil_Out32(DS_UART_N + UART_CTRL, 3);      /* reset FIFOs, interrupts off */
    Xil_Out32(DS_UART_U + UART_CTRL, 3);
    Xil_Out32(DS_GPIO, CAM_CTL_WR_HIGH);
    Xil_Out32(DS_MONITOR, 0);
    start_timer(0);                           /* counter 0: hardware_time() */
    for (unsigned i = 0; i < sizeof irq; ++i) {
        if (offBit[i] != 0xff && ((g_testOff >> offBit[i]) & 1u)) continue;   /* B2 */
        /* SDT BSP: the port's install/enable take the SPI number (GIC ID - 32, type SPI = 0)
         * and add the offset 32 themselves (xinterrupt_wrap.c XGet_IntrOffset). Passing 61..65
         * made it 93..97 and XScuGic_Connect asserted on ID >= 95. The distributor call below
         * still takes the real GIC ID. */
        const uint16_t spi = (uint16_t)(irq[i] - 32u);
        if (xPortInstallInterruptHandler(spi, handlers[i], (void *)arg[i]) != pdPASS) return 0;
        XScuGic_SetPriTrigTypeByDistAddr(DS_GIC_DIST, irq[i], 0xa0, trigger[i]);
        vPortEnableInterrupt(spi);
    }
    if (!link_off(0)) Xil_Out32(DS_UART_N + UART_CTRL, 0x10);   /* interrupt enable */
    if (!link_off(1)) Xil_Out32(DS_UART_U + UART_CTRL, 0x10);
    return 1;
}

/* run-time stats clock: counter 1 of the AXI timer, 10 us per count */
static uint64_t runtime_cycles;
static uint32_t runtime_last;
void hardware_runtime_start(void)
{
    runtime_cycles = 0;
    if (g_testOff & 0x20u) return;                /* B2: no AXI timer */
    start_timer(0x10);
    runtime_last = Xil_In32(DS_TIMER + 0x18);
}
uint32_t hardware_runtime_counter(void)
{
    if (g_testOff & 0x20u) return (uint32_t)(xTaskGetTickCount() / 10u);   /* B2: same 10 ms units */
    uint32_t now = Xil_In32(DS_TIMER + 0x18);
    runtime_cycles += (uint32_t)(now - runtime_last);
    runtime_last = now;
    return (uint32_t)(runtime_cycles / 1000u);
}

/* ---------------------------------------------------------------- AXI DMA (S2MM, simple mode) */
void hardware_dma_begin(unsigned video, void *buffer, unsigned bytes)
{
    uint32_t base = dma_base(video);
    Xil_DCacheFlushRange((UINTPTR)buffer, bytes);
    Xil_Out32(base + S2MM + 4, 0x7000u);                  /* clear stale interrupt flags */
    Xil_Out32(base + S2MM, 0x0001);                       /* RS only: completion is polled (as the verified build) */
    Xil_Out32(base + S2MM + 0x18, (uint32_t)(uintptr_t)buffer);
    Xil_Out32(base + S2MM + 0x28, bytes);
}
int hardware_dma_finish(unsigned video, void *buffer, unsigned bytes)
{
    uint32_t status = Xil_In32(dma_base(video) + S2MM + 4);
    if ((status & 0x72u) != 2u || Xil_In32(dma_base(video) + S2MM + 0x28) != bytes) return 0;
    Xil_DCacheInvalidateRange((UINTPTR)buffer, bytes);
    return 1;
}
/* 1 = done (cache invalidated), 0 = still running, -1 = DMA error or wrong length */
int hardware_dma_poll(unsigned video, void *buffer, unsigned bytes)
{
    uint32_t status = Xil_In32(dma_base(video) + S2MM + 4);
    if (status & 0x71u) return -1;                       /* halted or error bits */
    if (!(status & 2u)) return 0;
    if (Xil_In32(dma_base(video) + S2MM + 0x28) != bytes) return -1;
    Xil_DCacheInvalidateRange((UINTPTR)buffer, bytes);
    return 1;
}
void hardware_dma_abort(unsigned video)
{
    uint32_t address = dma_base(video) + S2MM;
    Xil_Out32(address, 4);
    for (unsigned i = 0; i < 100000 && (Xil_In32(address) & 4u); ++i) {}
}

/* ---------------------------------------------------------------- camera */
void hardware_camera_request(uint32_t ctl)
{
    ctl &= ~CAM_CTL_REQUEST;
    Xil_Out32(DS_GPIO, ctl | CAM_CTL_REQUEST);
    Xil_Out32(DS_GPIO, ctl);
}

/* QVGA YUV422 register table (same as camtest, checked on the board: PID 0x76) */
static const uint8_t camera_table[][2] = {
    {0x11,0x01},{0x12,0x10},{0x0c,0x04},{0x3e,0x19},
    {0x70,0x3a},{0x71,0x35},{0x72,0x11},{0x73,0xf1},{0xa2,0x02},
    {0x8c,0},{0x04,0},{0x40,0xc0},{0x14,0x18},{0x3a,0x04},
    {0x4f,0x80},{0x50,0x80},{0x51,0},{0x52,0x22},{0x53,0x5e},
    {0x54,0x80},{0x58,0x9e},{0x3d,0xc0},{0x15,0},
    {0x17,0x15},{0x18,0x03},{0x32,0x80},{0x19,0x03},{0x1a,0x7b},
    {0x03,0x00},{0x13,0xe7}
};
/* v4.3 image-quality preset: the OmniVision defaults used by the Linux ov7670 driver
 * (drivers/media/i2c/ov7670.c, ov7670_default_regs): gamma curve, AEC/AGC targets and
 * histogram AEC, the undocumented "magic" block, de-noise / edge. Written after the table
 * above, COM8 (0x13 = 0xe7: fast AEC, AEC step, band filter, AGC, AWB, AEC) again at the end.
 * Left out on purpose: 0x6b = 0x4a (DBLV, PLL x4: would multiply the pixel clock the FIFO
 * writes with) and every clock / format / window register (0x11 0x12 0x17-0x1a 0x32 0x03 0x0c
 * 0x3e 0x70-0x73 0xa2 stay as in the verified table). */
static const uint8_t camera_quality[][2] = {
    {0x7a,0x20},{0x7b,0x10},{0x7c,0x1e},{0x7d,0x35},{0x7e,0x5a},{0x7f,0x69},{0x80,0x76},
    {0x81,0x80},{0x82,0x88},{0x83,0x8f},{0x84,0x96},{0x85,0xa3},{0x86,0xaf},{0x87,0xc4},
    {0x88,0xd7},{0x89,0xe8},
    {0x00,0x00},{0x10,0x00},{0x0d,0x40},{0x14,0x18},{0xa5,0x05},{0xab,0x07},
    {0x24,0x95},{0x25,0x33},{0x26,0xe3},{0x9f,0x78},{0xa0,0x68},{0xa6,0xd8},{0xa7,0xd8},
    {0xa8,0xf0},{0xa9,0x90},{0xaa,0x94},
    {0x16,0x02},{0x1e,0x07},{0x21,0x02},{0x22,0x91},{0x29,0x07},{0x33,0x0b},{0x35,0x0b},
    {0x37,0x1d},{0x38,0x71},{0x39,0x2a},{0x3c,0x78},{0x4d,0x40},{0x4e,0x20},{0x69,0x00},
    {0x74,0x10},{0x8d,0x4f},{0x8e,0x00},{0x8f,0x00},{0x90,0x00},{0x91,0x00},{0x96,0x00},
    {0x9a,0x00},{0xb0,0x84},{0xb1,0x0c},{0xb2,0x0e},{0xb3,0x82},{0xb8,0x0a},
    {0x41,0x08},{0x3f,0x00},{0x4c,0x00},{0x77,0x01},{0x4b,0x09},{0x41,0x38},{0x96,0x00},
    {0x9a,0x84},
    {0x13,0xe7}
};
/* v5 (from camdirect v2, verified on the board): the Xilinx IIC calls wait without a time limit
 * if SCL/SDA misbehave. Before each transfer make sure the bus is free (SR 0x104 bit 2 = bus
 * busy), otherwise reset the IIC core (RESETR 0x40 = 0xA) and report a failure instead of hanging. */
static int sccb_bus_free(void)
{
    for (unsigned i = 0; i < 20000u; ++i)                   /* ~ a few ms */
        if (!(Xil_In32(DS_IIC + 0x104u) & 0x04u)) return 1;
    Xil_Out32(DS_IIC + 0x40u, 0x0Au);
    return 0;
}
static int sccb_write(uint8_t reg, uint8_t val)
{
    if (!sccb_bus_free()) return 0;
    uint8_t b[2] = {reg, val};
    return XIic_Send(DS_IIC, OV7670_ADDR, b, 2, XIIC_STOP) == 2;
}
static int sccb_read(uint8_t reg, uint8_t *val)
{
    if (!sccb_bus_free()) return 0;
    if (XIic_Send(DS_IIC, OV7670_ADDR, &reg, 1, XIIC_STOP) != 1) return 0;
    return XIic_Recv(DS_IIC, OV7670_ADDR, val, 1, XIIC_STOP) == 1;
}
int hardware_camera_reg(uint8_t reg, uint8_t val) { return sccb_write(reg, val); }
int hardware_camera_read(uint8_t reg, uint8_t *val) { return sccb_read(reg, val); }   /* v5 */

int hardware_camera_init(void) { return hardware_camera_init2(CAM_QUALITY_DEFAULT); }

int hardware_camera_init2(int quality)
{
    if (g_testOff & 4u) return 0;                 /* B2: camera off */
    uint8_t pid = 0;
    XIic_DynInit(DS_IIC);
    if (!sccb_read(0x0a, &pid) || pid != 0x76) return 0;
    if (!sccb_write(0x12, 0x80)) return 0;
    vTaskDelay(pdMS_TO_TICKS(30));
    for (unsigned i = 0; i < sizeof camera_table / sizeof camera_table[0]; ++i)
        if (!sccb_write(camera_table[i][0], camera_table[i][1])) return 0;
    if (quality)                                  /* v4.3: image-quality preset (default on) */
        for (unsigned i = 0; i < sizeof camera_quality / sizeof camera_quality[0]; ++i)
            if (!sccb_write(camera_quality[i][0], camera_quality[i][1])) return 0;
    return 1;
}

/* ---------------------------------------------------------------- misc */
uint16_t hardware_gas(unsigned channel)
{
    if (g_testOff & 8u) return 0;                 /* B2: XADC off */
    return (uint16_t)((Xil_In32(DS_XADC + 0x240 + 4 * channel) >> 4) & 4095u);
}
uint32_t hardware_time(void) { return Xil_In32(DS_TIMER + 8); }
void hardware_alarm(unsigned on) { if (!(g_testOff & 0x80u)) Xil_Out32(DS_MONITOR, on != 0); }
uint32_t hardware_alarm_latency(void) { return (g_testOff & 0x80u) ? 0 : Xil_In32(DS_MONITOR + 8); }

int hardware_has_display(void)
{
#ifdef DS_DISPLAY
    return 1;
#else
    return 0;
#endif
}
void hardware_display_pixel(unsigned index, uint8_t value)
{
#ifdef DS_DISPLAY
    uint32_t word = ((uint32_t)index << 8) | value;
    Xil_Out32(DS_DISPLAY, word);
    Xil_Out32(DS_DISPLAY, word | 0x80000000u);
#else
    (void)index; (void)value;
#endif
}
