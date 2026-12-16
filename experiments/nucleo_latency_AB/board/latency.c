#include "board.h"
#include "latency.h"
#include <stdio.h>
#include <string.h>

#ifdef DONSA_FREERTOS
#define MODE "freertos"
#else
#define MODE "superloop"
#endif

/* One test at a time. The monitor consumes the result before the next pulse.
 * All producers run in EXTI or with EXTI masked, except the final PC1 mark. */
typedef struct {
    uint32_t trial, start, stop, event;
    uint8_t pending, ready, fell, stopped, signalled, interrupted;
} Sample;

static volatile Sample sample;
static volatile int relayOn;
static uint32_t sequence;

void latency_edge(uint32_t at, int active)
{
    if (!active) {
        if (sample.pending && !sample.stopped) sample.fell = 1;
        return;
    }
    ++sequence;
    if (sample.pending) {
        sample.interrupted = 1;
        return;
    }
    sample = (Sample){.trial = sequence, .start = at, .pending = 1,
                      .ready = relayOn && app_ready()};
}

void latency_relay(int on, uint32_t at)
{
    if (relayOn && !on && sample.pending && !sample.stopped) {
        sample.stop = at;
        sample.stopped = 1;
        if (!app_local_stop()) sample.ready = 0;
    }
    relayOn = on;
}

void latency_event(uint32_t at)
{
    if (sample.pending && sample.stopped && !sample.signalled && app_local_stop()) {
        sample.event = at;
        sample.signalled = 1;
    }
}

void latency_header(void)
{
    static const char header[] =
        "mode,trial,input_us,event_us,stop_us,event_delay_us,stop_delay_us,stop_ok,status\r\n";
    board_uart(2, (const uint8_t *)header, sizeof header - 1);
}

/* Extend each row relative to start. Unsigned cycle subtraction handles wrap. */
void latency_poll(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!sample.pending || (!sample.stopped && !sample.fell && sample.ready &&
                            DWT->CYCCNT - sample.start < SystemCoreClock)) {
        __set_PRIMASK(mask);
        return;
    }
    Sample s = sample;
    sample.pending = 0;
    __set_PRIMASK(mask);

    uint32_t perUs = SystemCoreClock / 1000000u;
    unsigned long start = s.start / perUs;
    unsigned long stop = (s.stop - s.start) / perUs;
    unsigned long event = (s.event - s.start) / perUs;
    const char *status = s.interrupted ? "overlap" : !s.ready ? "not_ready" :
                         s.fell ? "short_pulse" : !s.stopped ? "timeout" :
                         !s.signalled ? "no_pc1" : "ok";
    int ok = s.ready && !s.interrupted && !s.fell && s.stopped;
    char eventTime[16] = "", stopTime[16] = "", eventDelay[16] = "", stopDelay[16] = "";
    if (ok) {
        snprintf(stopTime, sizeof stopTime, "%lu", start + stop);
        snprintf(stopDelay, sizeof stopDelay, "%lu", stop);
        if (s.signalled) {
            snprintf(eventTime, sizeof eventTime, "%lu", start + event);
            snprintf(eventDelay, sizeof eventDelay, "%lu", event);
        }
    }
    char line[144];
    snprintf(line, sizeof line, MODE ",%lu,%lu,%s,%s,%s,%s,%d,%s\r\n",
             (unsigned long)s.trial, start, eventTime, stopTime, eventDelay, stopDelay, ok, status);
    board_uart(2, (const uint8_t *)line, strlen(line));
}
