/*
 * 돈사 지킴이 - Nucleo-F103RB (ventilation + fire sensors), FreeRTOS.
 *   6 vSafetyTask  flame EXTI -> binary semaphore. Event line + URGENT report on every change.
 *                  flame + motor hot -> fan off at once, without waiting for the Zybo.
 *   5 vFanTask     button / Zybo command / air temperature -> relay
 *   4 vCommTask    frames with the Zybo, urgent queue first (SendToFront), ACK + retry
 *   2 vEnvTask     DS18B20 (motor surface) + DHT11 (air), motor hot start/end = URGENT
 *   1 vMonitorTask status on the ST-Link UART, keys: 1/0/t fan, h = simulate motor hot
 */
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
#include "donsa.h"
#include "reliable.h"
#include <stdarg.h>
#include <stdio.h>

#define HOT_ON_DECI     450     /* motor surface: hot at 45.0 C ... */
#define HOT_OFF_DECI    400     /* ... clear below 40.0 C (hysteresis) */
#define FAN_AUTO_ON     300     /* air >= 30.0 C turns the fan on (0 = off) */
#define FAN_AUTO_OFF    280
#define REPORT_MS       500     /* SAFETY refresh, the Zybo keeps a state for 3 s */

static QueueHandle_t rxBytes, urgentQ, normalQ;
static SemaphoreHandle_t flameEvent, printLock;
static TimerHandle_t refreshTimer;
static TaskHandle_t hSafety, hComm;
static volatile uint8_t flame, hot, safeStop, remoteStop, desired = 1, autoOn, simHot;
static volatile int16_t motorDeci = -1000, airDeci = -1000, humDeci = -1;
static volatile int flameAdc = -1, flameBase = -1;
static volatile uint32_t rxFrames, txSafety, retries, changes;
static TaskHandle_t hFan, hEnv, hMonitor;

static uint8_t fan_on(void) { return (desired || autoOn) && !safeStop && !remoteStop; }
static uint8_t state_bits(void)
{
    return (uint8_t)((flame ? DS_FLAME : 0) | (hot ? DS_HOT : 0) | (safeStop ? DS_LOCAL_STOP : 0) |
                     (fan_on() ? DS_FAN_ON : 0));
}
static void apply_relay(void)
{
    taskENTER_CRITICAL();                      /* safety (6) and fan (5) both drive it */
    board_relay(fan_on());
    taskEXIT_CRITICAL();
}

static void dbg(const char *fmt, ...)
{
    char b[120];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof b - 1) n = sizeof b - 1;
    xSemaphoreTake(printLock, portMAX_DELAY);  /* mutex: one writer on the debug UART */
    board_uart(2, (const uint8_t *)b, (unsigned)n);
    xSemaphoreGive(printLock);
}

/* ---------------------------------------------------------------- ISRs */
void app_uart_irq(uint8_t byte)
{
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(rxBytes, &byte, &wake);
    portYIELD_FROM_ISR(wake);
}
void app_flame_irq(void)
{
    BaseType_t wake = pdFALSE;
    xSemaphoreGiveFromISR(flameEvent, &wake);
    portYIELD_FROM_ISR(wake);
}
static void refresh_cb(TimerHandle_t t) { (void)t; xTaskNotify(hComm, 1, eSetBits); }

/* ---------------------------------------------------------------- vSafetyTask (6) */
static void safety_task(void *arg)
{
    (void)arg;
    uint8_t previous = 0xff;
    int base256 = -1;
    board_start_irq();
    for (;;) {
        /* EXTI edge, motor hot change (notify from env) or 20 ms poll for the analog output */
        int edge = xSemaphoreTake(flameEvent, pdMS_TO_TICKS(20)) == pdTRUE;
        ulTaskNotifyTake(pdTRUE, 0);
        if (edge) {                                     /* EXTI debounce: level must hold 5 ms */
            int first = board_flame_do();
            vTaskDelay(pdMS_TO_TICKS(5));
            if (board_flame_do() != first) continue;
            xSemaphoreTake(flameEvent, 0);              /* drop bounces */
        }
        int a0 = board_flame_adc(), diff = 0;
        if (a0 >= 0) {
            if (base256 < 0) base256 = a0 << 8;
            diff = a0 - (base256 >> 8);
            if (diff < 0) diff = -diff;
            if (diff < FLAME_A0_DELTA) base256 += ((a0 << 8) - base256) >> 8;   /* follow only when no flame */
            flameAdc = a0; flameBase = base256 >> 8;
        }
        flame = (uint8_t)(board_flame_do() || diff >= FLAME_A0_DELTA);
        safeStop = flame && hot;                        /* local stop: no Zybo needed */
        apply_relay();
        uint8_t now = state_bits();
        if (now != previous) {
            board_event_line(1);                        /* the Zybo hears it before the packet */
            DsPacket p = {DS_SAFETY, 0, 1, {now}};
            xQueueSendToFront(urgentQ, &p, 0);
            xTaskNotify(hComm, 2, eSetBits);
            ++changes;                                  /* printed by the monitor task (prio 1) */
            previous = now;
        } else board_event_line(0);
    }
}

/* ---------------------------------------------------------------- vFanTask (5) */
static void fan_task(void *arg)
{
    (void)arg;
    int stable = 0, count = 0;
    uint8_t last = 0xff;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        int b = board_button();
        if (b != stable && ++count >= 3) {              /* 30 ms debounce, act on press */
            stable = b; count = 0;
            if (b) desired ^= 1u;
        } else if (b == stable) count = 0;
        if (FAN_AUTO_ON && airDeci > -1000)
            autoOn = (uint8_t)ds_hysteresis(autoOn, airDeci, FAN_AUTO_ON, FAN_AUTO_OFF);
        apply_relay();
        uint8_t on = fan_on();
        if (on != last) { last = on; xSemaphoreGive(flameEvent); }   /* safety task re-reports FAN_ON */
    }
}

/* ---------------------------------------------------------------- vCommTask (4) */
static void tx(const DsPacket *p)
{
    uint8_t frame[DS_FRAME];
    board_uart(1, frame, (unsigned)ds_encode(p, frame));
}
static void comm_task(void *arg)
{
    (void)arg;
    DsParser parser = {0};
    DsPending report = {0};
    uint8_t seq = 0;
    xTimerStart(refreshTimer, 0);
    for (;;) {
        uint32_t why = 0;
        xTaskNotifyWait(0, UINT32_MAX, &why, pdMS_TO_TICKS(5));
        uint32_t now = xTaskGetTickCount();
        DsPacket p;
        uint8_t byte;
        for (unsigned budget = 64; budget && xQueueReceive(rxBytes, &byte, 0) == pdPASS; --budget) {
            if (ds_rx(&parser, byte, &p) != 1) continue;
            ++rxFrames;
            if (p.type == DS_FAN_STOP && p.len == 1) {
                remoteStop = !!p.data[0];
                apply_relay();
                DsPacket ack = {DS_ACK, p.seq, 1, {DS_FAN_STOP}};
                tx(&ack);
                xSemaphoreGive(flameEvent);
            } else if (p.type == DS_MANUAL && p.len == 1) {
                desired = !!p.data[0];
                apply_relay();
                xSemaphoreGive(flameEvent);
            } else if (p.type == DS_ACK) ds_ack(&report, &p);
        }
        /* urgent first: newest state replaces an unacknowledged older one */
        if (xQueueReceive(urgentQ, &p, 0) == pdPASS || (why & 1u)) {
            while (xQueueReceive(urgentQ, &p, 0) == pdPASS) {}
            DsPacket state = {DS_SAFETY, ++seq, 1, {state_bits()}};
            ds_offer(&report, &state);
        }
        int due = ds_due(&report, now, 160, 3);
        if (due > 0) { if (report.attempts > 1) ++retries; ++txSafety; tx(&report.packet); }
        else if (xQueueReceive(normalQ, &p, 0) == pdPASS) tx(&p);
    }
}

/* ---------------------------------------------------------------- vEnvTask (2) */
static void env_task(void *arg)
{
    (void)arg;
    unsigned round = 0;
    for (;;) {
        int16_t motor = 0, air = 0, hum = 0;
        int motorOk = board_motor_begin();
        vTaskDelay(pdMS_TO_TICKS(760));                 /* DS18B20 conversion */
        motorOk = motorOk && board_motor_read(&motor);
        int airOk = 0;
        if ((round++ & 1u) == 0) airOk = board_dht11(&air, &hum) == 1;   /* DHT11: every 2 s */
        if (motorOk) motorDeci = motor;
        if (airOk) { airDeci = air; humDeci = hum; }
        int value = simHot ? 999 : motorDeci;
        uint8_t h = (uint8_t)((motorOk || simHot) && ds_hysteresis(hot, value, HOT_ON_DECI, HOT_OFF_DECI));
        if (h != hot) {
            hot = h;
            xTaskNotifyGive(hSafety);                   /* safety task sends the URGENT change */
            xSemaphoreGive(flameEvent);
        }
        DsPacket env = {DS_ENV, 0, 7, {(uint8_t)((motorDeci > -1000) | ((airDeci > -1000) << 1)),
            (uint8_t)motorDeci, (uint8_t)((uint16_t)motorDeci >> 8), (uint8_t)airDeci,
            (uint8_t)((uint16_t)airDeci >> 8), (uint8_t)humDeci, (uint8_t)((uint16_t)humDeci >> 8)}};
        xQueueSend(normalQ, &env, 0);
        vTaskDelay(pdMS_TO_TICKS(240));
    }
}

/* ---------------------------------------------------------------- vMonitorTask (1) */
static void deci(char *b, int v)
{
    if (v <= -1000) { b[0] = '-'; b[1] = '-'; b[2] = 0; return; }
    snprintf(b, 10, "%s%d.%d", v < 0 ? "-" : "", (v < 0 ? -v : v) / 10, (v < 0 ? -v : v) % 10);
}
static void monitor_task(void *arg)
{
    (void)arg;
    dbg("\r\n==== pig-barn guard: Nucleo (FreeRTOS) ====\r\nkeys: 1/0/t fan, h motor-hot test\r\n");
    TickType_t last = xTaskGetTickCount();
    uint32_t seen = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        int c = board_debug_getc();
        if (c == '1') desired = 1;
        else if (c == '0') desired = 0;
        else if (c == 't') desired ^= 1u;
        else if (c == 'h') { simHot ^= 1u; dbg("motor-hot test %s\r\n", simHot ? "ON" : "OFF"); }
        if (c >= 0) { apply_relay(); xSemaphoreGive(flameEvent); }
        if (changes != seen) {
            seen = changes;
            dbg("[state] flame=%u hot=%u local_stop=%u zybo_stop=%u fan=%s\r\n", flame, hot, safeStop,
                    remoteStop, fan_on() ? "ON" : "OFF");
        }
        if (xTaskGetTickCount() - last < pdMS_TO_TICKS(1000)) continue;
        last = xTaskGetTickCount();
        char m[10], a[10], h[10];
        deci(m, motorDeci); deci(a, airDeci); deci(h, humDeci);
        dbg("fan %s (btn=%u auto=%u zybo_stop=%u local_stop=%u) | flame %u (A0 %d base %d) | motor %sC hot %u | "
                "air %sC %s%% | rx %lu tx %lu retry %lu | free stack s%u f%u c%u e%u m%u heap %u\r\n",
                fan_on() ? "ON " : "OFF", desired, autoOn, remoteStop, safeStop, flame, flameAdc, flameBase,
                m, hot, a, h, (unsigned long)rxFrames, (unsigned long)txSafety, (unsigned long)retries,
                (unsigned)uxTaskGetStackHighWaterMark(hSafety), (unsigned)uxTaskGetStackHighWaterMark(hFan),
                (unsigned)uxTaskGetStackHighWaterMark(hComm), (unsigned)uxTaskGetStackHighWaterMark(hEnv),
                (unsigned)uxTaskGetStackHighWaterMark(hMonitor),
                (unsigned)xPortGetFreeHeapSize());
    }
}

int main(void)
{
    board_init();
    SysTick->CTRL = 0;                                  /* restarted by the scheduler */
    rxBytes = xQueueCreate(64, sizeof(uint8_t));
    urgentQ = xQueueCreate(4, sizeof(DsPacket));
    normalQ = xQueueCreate(4, sizeof(DsPacket));
    flameEvent = xSemaphoreCreateBinary();
    printLock = xSemaphoreCreateMutex();
    refreshTimer = xTimerCreate("refresh", pdMS_TO_TICKS(REPORT_MS), pdTRUE, NULL, refresh_cb);
    configASSERT(rxBytes && urgentQ && normalQ && flameEvent && printLock && refreshTimer);
    configASSERT(xTaskCreate(safety_task, "safety", 160, NULL, 6, &hSafety) == pdPASS);
    configASSERT(xTaskCreate(fan_task, "fan", 128, NULL, 5, &hFan) == pdPASS);
    configASSERT(xTaskCreate(comm_task, "comm", 192, NULL, 4, &hComm) == pdPASS);
    configASSERT(xTaskCreate(env_task, "env", 160, NULL, 2, &hEnv) == pdPASS);
    configASSERT(xTaskCreate(monitor_task, "monitor", 320, NULL, 1, &hMonitor) == pdPASS);
    vTaskStartScheduler();
    for (;;) {}
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task; (void)name;
    board_relay(0);
    configASSERT(0);
}
void vApplicationMallocFailedHook(void) { configASSERT(0); }
