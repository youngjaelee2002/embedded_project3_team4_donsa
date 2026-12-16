/* Nucleo F103RB v5. Cooperative foreground with EXTI and UART interrupts. */
#include "board.h"
#include "latency.h"
#include "donsa.h"
#include "reliable.h"
#include <stdarg.h>
#include <stdio.h>

#define HOT_ON_DECI     450     /* motor surface: hot at 45.0 C ... */
#define HOT_OFF_DECI    400     /* ... clear below 40.0 C (hysteresis) */
#define FAN_AUTO_ON     300     /* air >= 30.0 C turns the fan on (0 = off) */
#define FAN_AUTO_OFF    280
#define REPORT_MS       500     /* SAFETY refresh, the Zybo keeps a state for 3 s */

static volatile uint8_t flame, hot, safeStop, remoteStop, desired = 1, autoOn, simHot;
static volatile int16_t motorDeci = -1000, airDeci = -1000, humDeci = -1;
static volatile int flameAdc = -1, flameBase = -1;
static volatile uint32_t rxFrames, txSafety, retries, changes;
static uint8_t fan_on(void) { return (desired || autoOn) && !safeStop && !remoteStop; }
static uint8_t state_bits(void)
{
    return (uint8_t)((flame ? DS_FLAME : 0) | (hot ? DS_HOT : 0) | (safeStop ? DS_LOCAL_STOP : 0) |
                     (fan_on() ? DS_FAN_ON : 0));
}

int app_ready(void) { return hot && !flame && !remoteStop && fan_on(); }
int app_local_stop(void) { return safeStop && !remoteStop; }


static volatile uint8_t checkRequested;
static volatile uint8_t rx[64], head, tail;
static uint8_t urgent, envReady;
static DsPacket environment;

void app_uart_irq(uint8_t byte)
{
    uint8_t next = (head + 1u) % sizeof rx;
    if (next != tail) {
        rx[head] = byte;
        head = next;
    }
}
static void request_check(void) { checkRequested = 1; }
void app_flame_irq(void) { request_check(); }

static void apply_relay(void)
{
    __disable_irq();
    board_relay(fan_on());
    __enable_irq();
}

static void dbg(const char *fmt, ...)
{
    char b[120];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof b - 1) n = sizeof b - 1;
    board_uart(2, (const uint8_t *)b, (unsigned)n);
}


static void safety_step(uint32_t ms)
{
    static int base256 = -1, first;
    static uint8_t previous = 0xff, checking;
    static uint32_t last;
    if (checking) {
        if (ms - last < 5u) return;
        checking = 0;
        if (board_flame_do() != first) { request_check(); return; }
    } else if (checkRequested) {
        checkRequested = 0;
        first = board_flame_do();
        checking = 1;
        last = ms;
        return;
    } else if (ms - last < 20u) return;
    last = ms;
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
        urgent = 1;
        ++changes;
        previous = now;
    } else board_event_line(0);
}

static void fan_step(uint32_t ms)
{
    static int stable, count;
    static uint8_t last = 0xff;
    static uint32_t poll;
    if (ms - poll < 10u) return;
    poll = ms;
    int b = board_button();
    if (b != stable && ++count >= 3) {              /* 30 ms debounce, act on press */
        stable = b; count = 0;
        if (b) desired ^= 1u;
    } else if (b == stable) count = 0;
    if (FAN_AUTO_ON && airDeci > -1000)
        autoOn = (uint8_t)ds_hysteresis(autoOn, airDeci, FAN_AUTO_ON, FAN_AUTO_OFF);
    apply_relay();
    uint8_t on = fan_on();
    if (on != last) { last = on; request_check(); }   /* safety task re-reports FAN_ON */
}

static void tx(const DsPacket *p)
{
    uint8_t frame[DS_FRAME];
    board_uart(1, frame, (unsigned)ds_encode(p, frame));
}
static void comm_step(uint32_t now)
{
    static DsParser parser;
    static DsPending report;
    static uint8_t seq;
    static uint32_t refresh, last;
    if (!urgent && now - last < 5u) return;
    last = now;
    DsPacket p;
    for (unsigned budget = 64; budget && tail != head; --budget) {
        uint8_t byte = rx[tail];
        tail = (tail + 1u) % sizeof rx;
        if (ds_rx(&parser, byte, &p) != 1) continue;
        ++rxFrames;
        if (p.type == DS_FAN_STOP && p.len == 1) {
            remoteStop = !!p.data[0];
            apply_relay();
            DsPacket ack = {DS_ACK, p.seq, 1, {DS_FAN_STOP}};
            tx(&ack);
            request_check();
        } else if (p.type == DS_MANUAL && p.len == 1) {
            desired = !!p.data[0];
            apply_relay();
            request_check();
        } else if (p.type == DS_ACK) ds_ack(&report, &p);
    }
    if (urgent || now - refresh >= REPORT_MS) {
        urgent = 0;
        refresh = now;
        DsPacket state = {DS_SAFETY, ++seq, 1, {state_bits()}};
        ds_offer(&report, &state);
    }
    int due = ds_due(&report, now, 160, 3);
    if (due > 0) {
        if (report.attempts > 1) ++retries;
        ++txSafety;
        tx(&report.packet);
    } else if (envReady) {
        envReady = 0;
        tx(&environment);
    }
}

static void env_step(uint32_t now)
{
    static uint32_t since, wait, round;
    static int converting, motorOk;
    if (now - since < wait) return;
    if (!converting) {
        motorOk = board_motor_begin();
        converting = 1;
        since = HAL_GetTick();
        wait = 760;
        return;
    }
    int16_t motor = 0, air = 0, hum = 0;
    motorOk = motorOk && board_motor_read(&motor);
    int airOk = 0;
    if ((round++ & 1u) == 0) airOk = board_dht11(&air, &hum) == 1;   /* DHT11: every 2 s */
    if (motorOk) motorDeci = motor;
    if (airOk) { airDeci = air; humDeci = hum; }
    int value = simHot ? 999 : motorDeci;
    uint8_t h = (uint8_t)((motorOk || simHot) && ds_hysteresis(hot, value, HOT_ON_DECI, HOT_OFF_DECI));
    if (h != hot) {
        hot = h;
        request_check();
    }
    DsPacket env = {DS_ENV, 0, 7, {(uint8_t)((motorDeci > -1000) | ((airDeci > -1000) << 1)),
        (uint8_t)motorDeci, (uint8_t)((uint16_t)motorDeci >> 8), (uint8_t)airDeci,
        (uint8_t)((uint16_t)airDeci >> 8), (uint8_t)humDeci, (uint8_t)((uint16_t)humDeci >> 8)}};
    environment = env;
    envReady = 1;
    converting = 0;
    since = HAL_GetTick();
    wait = 240;
}

static void monitor_step(void)
{
    static uint8_t csv;
    static uint32_t last, seen;
    int c = board_debug_getc();
    if (c == 'c') {
        csv ^= 1u;
        if (csv) latency_header();
    } else if (c == '1' || c == '0' || c == 't' || c == 'h') {
        if (c == 'h') simHot ^= 1u;
        else if (c == 't') desired ^= 1u;
        else desired = c == '1';
        apply_relay();
        request_check();
        if (!csv && c == 'h') dbg("motor-hot test %s\r\n", simHot ? "ON" : "OFF");
    }
    latency_poll();
    if (csv) return;
    uint32_t now = HAL_GetTick();
    if (changes == seen && now - last < 1000u) return;
    seen = changes;
    last = now;
    dbg("flame=%u hot=%u fan=%u local=%u remote=%u ready=%u A0=%d base=%d\r\n",
        flame, hot, fan_on(), safeStop, remoteStop, app_ready() && !board_flame_do(),
        flameAdc, flameBase);
    dbg("motor_dC=%d air_dC=%d hum_dPct=%d rx=%lu tx=%lu retry=%lu\r\n",
        motorDeci, airDeci, humDeci, (unsigned long)rxFrames, (unsigned long)txSafety,
        (unsigned long)retries);
}

int main(void)
{
    board_init();
    board_start_irq();
    dbg("Superloop | 1/0/t fan, h hot, c CSV toggle\r\n");
    uint32_t monitor = 0;
    for (;;) {
        uint32_t now = HAL_GetTick();
        safety_step(now);
        fan_step(now);
        comm_step(now);
        env_step(now);
        if (now - monitor >= 50u) {
            monitor = now;
            monitor_step();
        }
    }
}
