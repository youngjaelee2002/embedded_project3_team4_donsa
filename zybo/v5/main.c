/*
 * 돈사 지킴이 (pig-barn guard) - Zybo Z7-20 PS application, FreeRTOS, OCM only.
 *
 * Task priorities follow the plan (section 5): "what happens if it is late?"
 *   7 alarm | 6 event, watchdog, comm TX, timer daemon | 5 audio, video, sensor
 *   4 cough CNN, fusion | 3 comm RX | 2 display | 1 log, record
 * DONSA_VARIANT 1 swaps CNN and the alarm path (wrong-priority comparison, plan 6.3 B).
 *
 * v4 (2026-12-14): the DDR works in 16-bit mode on this board (byte lane 3 is broken, ddr_log2..4,
 * ddr16_log). Loaded with run_ddr.tcl the DDR is on: the camera is read as full frames into the DDR
 * and sent to the viewer (320x240 grey image built there).
 * v4.1: frames sent as 4-byte means (38,400 B), console 2 Mbaud with a TX-FIFO-empty interrupt.
 * v4 needs the DDR (image buffers in .ddr_bss): without it main() stops with a message.
 * The OCM-only v3 build (fw/donsa_v3.elf, run.cmd) stays the fallback.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
#include "event_groups.h"
#include "message_buffer.h"
#include "stream_buffer.h"
#include "xil_printf.h"
#include "xuartps_hw.h"
#include "xil_io.h"
#include "xscugic.h"
#include "donsa.h"
#include "reliable.h"
#include "hardware.h"
#include "platform_config.h"
#include "config.h"
#include "xil_cache.h"
#include "xil_cache_l.h"
#include "xil_mmu.h"
#include "cnn.h"
#include "zone.h"
#include "mic_select.h"
#include "vision.h"
#include "mq5.h"
#include "label_find.h"
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

_Static_assert(configTICK_RATE_HZ == 1000, "Set the Zybo FreeRTOS BSP tick to 1000 Hz");

#ifndef DONSA_VARIANT
#define DONSA_VARIANT 2         /* 2 = designed priorities, 1 = wrong priorities (CNN above alarm) */
#endif
#if DONSA_VARIANT == 1
#define PRIO_ALARM 4
#define PRIO_EVENT 4
#define PRIO_CNN   7
#else
#define PRIO_ALARM 7
#define PRIO_EVENT 6
#define PRIO_CNN   4
#endif

/* ------------------------------------------------------------------ notification bits */
#define EV_LINE        0x01u    /* event line from Nucleo (PL interrupt) */
#define EV_URGENT_PKT  0x02u    /* urgent packet in a message buffer */
#define EV_GAS         0x04u    /* gas flag changed */
#define EV_SMOKE       0x08u    /* smoke flag changed */
#define EV_RECHECK     0x10u    /* periodic re-check / status alerts changed */
#define TX_REMIND      0x01u
/* event group bits */
#define SYS_READY_AUDIO 0x001u
#define SYS_READY_VIDEO 0x002u
#define SYS_READY_COMM  0x004u
#define SYS_READY_ALL   (SYS_READY_AUDIO | SYS_READY_VIDEO | SYS_READY_COMM)
#define SYS_FAN_ON      0x010u
#define SYS_CAM_OK      0x020u
#define SYS_POWER_OK    0x040u
#define SYS_LINK_N      0x080u
#define SYS_LINK_U      0x100u

typedef struct { uint8_t link; DsPacket p; } Incoming;
typedef struct { uint8_t fire, valid; uint16_t raw; } GasState;     /* MQ-5 on Uno A2 */
typedef struct { uint32_t ms; float p, x, y, err; uint8_t located; } CoughEvent;
typedef struct { uint8_t kind; int16_t a, b, c; } FusionMsg;     /* kind: 1 env, 2 water */
typedef struct { uint32_t ms; uint16_t peak[3]; } LevelRecord;
typedef struct { char text[72]; } LogMsg;

/* ------------------------------------------------------------------ RTOS objects */
static MessageBufferHandle_t emergency[2];         /* ISR -> event task, urgent packets */
static StreamBufferHandle_t levelStream;           /* audio task -> fusion, block levels */
static QueueHandle_t ordinary, txUrgent, txNormal, logQ, coughQ, fusionQ, mq5Q;
static QueueHandle_t gasMail, smokeMail, sceneMail, alertMail;   /* length-1 mailboxes */
static QueueSetHandle_t fusionSet;
static SemaphoreHandle_t cnnSlots, windowReady, printLock, bigLock;
static EventGroupHandle_t sys;
static TimerHandle_t recheckTimer, reminderTimer;
static TaskHandle_t hEvent, hAlarm, hAudio, hVideo, hTx, hRecord;

/* ------------------------------------------------------------------ shared state */
static DsParser parser[2];
static DsSafety safety;                            /* local gas/smoke + remote flame/hot */
static DsPending fanPending, alarmPending;         /* guarded by critical sections (prio 6 users) */
static volatile uint8_t operatorAck, currentAlerts, powerLost, waterLow;
static volatile uint16_t waterRaw = 0xffffu;    /* 2026-12-15: Uno A1 water level ADC code (DS_WATER len 3) */
static volatile uint32_t waterRawMs;
static volatile uint32_t lastRx[2], lastLine, lastSoundMs, fireRaisedAt;
static volatile uint32_t audioLost, skippedBlocks, videoFrames, videoDropped, videoBusy, cnnRuns, cnnMs, isrErrors;
static volatile uint32_t alive[8];
static volatile uint8_t textMode, dumpRequested;
static volatile uint8_t cameraOn = CAM_ENABLE_AT_BOOT;   /* 'v' key. Off: the video DMA is never touched */      /* console: viewer (binary) or text */
static volatile uint32_t lastProbX100;               /* CNN score of the last window x100 */
static volatile int32_t levelPeak;                  /* loudest block of the last status period */                 /* watchdog counters */
enum { W_AUDIO, W_VIDEO, W_SENSOR, W_CNN, W_FUSION, W_RX, W_DISPLAY, W_LOG };
static volatile CoughEvent lastCough;

static volatile int16_t airDeci = -1000, motorDeci = -1000, humidDeci = -1;

/* OCM placement: DMA buffers must be in low OCM (HP0 reaches 0x0..), CPU-only data may go high */
static int32_t audioBanks[2][AUDIO_FRAMES][3] __attribute__((aligned(64)));
static int16_t window[CNN_SAMPLES] __attribute__((section(".high_bss"), aligned(64)));
/* v4: full camera frames in the DDR (.ddr_bss, 16-bit DDR). Only touched when ddrOk. */
static uint8_t camRaw[CAM_FULL_BYTES] __attribute__((section(".ddr_bss"), aligned(64)));
static uint8_t camSnap[CAM_SNAP_BYTES] __attribute__((section(".ddr_bss"), aligned(64)));   /* v4.1: 4-byte means */
static volatile uint8_t ddrOk;          /* DDR running (run_ddr.tcl) and not faulted by g_testOff 0x400 */
static volatile uint8_t snapFull;       /* 1: camSnap holds a frame that the display task is sending */
_Static_assert(CAM_FULL_BYTES % 4 == 0, "4-byte means for the viewer");
static volatile uint8_t rawStream = 1;  /* 'h' key: send raw camera frames to the viewer */
/* v5: number cards found by label_find(), written by the video task, read by the fusion task */
typedef struct { uint8_t number, conf_pct; float x_cm, y_cm; } CardPos;
typedef struct { uint32_t t_ms; uint8_t n; CardPos card[LF_MAX_LABELS]; } CardScene;
static CardScene cards;                 /* guarded by cardLock */
static SemaphoreHandle_t cardLock;
static DgLabel cardFound[LF_MAX_LABELS];   /* video task only */
_Static_assert(V5_DMA_BYTES <= CAM_FULL_BYTES, "v5 frame must fit camRaw");
/* v4.2 run-time camera knobs (keys j / g / k), read by the video task */
static const uint8_t camPeriods[] = {CAM_PERIOD_MS, 60, 30};     /* 'j': video task pause, ms */
static const uint8_t camRckHalves[] = {CAM_RCK_HALF, 10, 20};     /* 'k': FIFO read 10 / 5 / 2.5 MHz */
static volatile uint8_t camPeriodIdx, camRckIdx;
/* v4.3: 'g' (CLKRC 0x00) removed: on the board 2026-12-14 it broke the picture (FIFO module) */
static volatile uint8_t camQuality = CAM_QUALITY_DEFAULT, camQualityApplied = CAM_QUALITY_DEFAULT;   /* 'q' */
static volatile uint8_t camPattern, camPatternApplied;           /* 'x': sensor colour-bar test pattern */
static volatile int8_t camBright, camBrightApplied;              /* 'e': brightness step -2..+2 */
static volatile uint8_t camLock = V5_LOCK_AT_BOOT, camLockApplied = 0xff;   /* v5 'g': exposure locked / auto */
static const uint8_t brightRegs[] = {0xb0, 0x98, 0x00, 0x18, 0x30}; /* 0x55 BRIGHT, sign-magnitude */
_Static_assert(CAM_FULL_BYTES % 64 == 0, "DMA buffer must be whole cache lines");
_Static_assert(CAM_BYTES * 8 <= CAM_FULL_BYTES, "robust buffer needs 8 FIFO bytes per output byte");

static uint32_t ms(void) { return (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS; }

/* DMA completion is polled every tick (the verified CNN build does the same).
 * 1 = done, 0 = timeout, -1 = DMA error */
static int dma_wait(unsigned video, void *buffer, unsigned bytes, uint32_t timeout_ms)
{
    uint32_t start = ms();
    for (;;) {
        int r = hardware_dma_poll(video, buffer, bytes);
        if (r) return r;
        if (ms() - start >= timeout_ms) return 0;
        vTaskDelay(1);
    }
}

/* ------------------------------------------------------------------ logging
 * log_msg(): non-blocking, safe for every task (copies into logQ, prio 1 prints it).
 * print_*(): direct printing under a recursive mutex, only for tasks <= 2. */
/* small formatter (%d %u %x %s %%, optional 0 and width): ~100 B of stack instead of the
 * kilobytes newlib vsnprintf needs, so every task can log */
static void format(char *out, unsigned size, const char *fmt, va_list ap)
{
    unsigned n = 0;
    while (*fmt && n + 1 < size) {
        if (*fmt != '%') { out[n++] = *fmt++; continue; }
        ++fmt;
        char pad = ' ';
        unsigned width = 0;
        if (*fmt == '0') { pad = '0'; ++fmt; }
        while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (unsigned)(*fmt++ - '0');
        char tmp[12];
        unsigned len = 0;
        const char *str = tmp;
        if (*fmt == 's') { str = va_arg(ap, const char *); len = (unsigned)strlen(str); }
        else if (*fmt == 'd' || *fmt == 'u' || *fmt == 'x') {
            unsigned base = *fmt == 'x' ? 16u : 10u;
            unsigned v;
            int neg = 0;
            if (*fmt == 'd') { int i = va_arg(ap, int); neg = i < 0; v = neg ? 0u - (unsigned)i : (unsigned)i; }
            else v = va_arg(ap, unsigned);
            char rev[12];
            unsigned k = 0;
            do { rev[k++] = "0123456789abcdef"[v % base]; v /= base; } while (v);
            if (neg) tmp[len++] = '-';
            while (k) tmp[len++] = rev[--k];
        } else { tmp[0] = *fmt ? *fmt : '%'; len = 1; }
        if (*fmt) ++fmt;
        for (; width > len && n + 1 < size; --width) out[n++] = pad;
        for (unsigned i = 0; i < len && n + 1 < size; ++i) out[n++] = str[i];
    }
    out[n] = 0;
}
static void log_msg(const char *fmt, ...)
{
    LogMsg m;
    va_list ap;
    va_start(ap, fmt);
    format(m.text, sizeof m.text, fmt, ap);
    va_end(ap);
    xQueueSend(logQ, &m, 0);
}
static void print_prefix(void)
{
    xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
    uint32_t t = ms();
    xil_printf("[%6u.%03u] ", (unsigned)(t / 1000), (unsigned)(t % 1000));
    xSemaphoreGiveRecursive(printLock);
}
static void print_line(const char *text)
{
    xSemaphoreTakeRecursive(printLock, portMAX_DELAY);   /* outer hold */
    print_prefix();                                       /* takes the same mutex again */
    xil_printf("%s\r\n", text);
    xSemaphoreGiveRecursive(printLock);
}

/* ------------------------------------------------------------------ ISRs (FromISR + yield) */
void app_uart_isr(unsigned link)
{
    BaseType_t wake = pdFALSE;
    uint8_t byte;
    for (unsigned n = 0; n < 16 && hardware_uart_read(link, &byte); ++n) {
        Incoming f = {.link = (uint8_t)link};
        if (ds_rx(&parser[link], byte, &f.p) != 1) continue;
        lastRx[link] = xTaskGetTickCountFromISR();
        if (f.p.type & DS_URGENT) {                       /* classify by TYPE bit 7 */
            if (xMessageBufferSendFromISR(emergency[link], &f, sizeof f, &wake) != sizeof f) ++isrErrors;
            xTaskNotifyFromISR(hEvent, EV_URGENT_PKT, eSetBits, &wake);
        } else if (xQueueSendFromISR(ordinary, &f, &wake) != pdPASS) ++isrErrors;
    }
    portYIELD_FROM_ISR(wake);
}
void app_dma_isr(unsigned video)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(video ? hVideo : hAudio, &wake);
    portYIELD_FROM_ISR(wake);
}
void app_event_isr(void)
{
    BaseType_t wake = pdFALSE;
    lastLine = xTaskGetTickCountFromISR();
    xTaskNotifyFromISR(hEvent, EV_LINE, eSetBits, &wake);
    portYIELD_FROM_ISR(wake);
}

/* ------------------------------------------------------------------ timers (callbacks only notify) */
static void recheck_cb(TimerHandle_t t) { (void)t; xTaskNotify(hEvent, EV_RECHECK, eSetBits); }
static void reminder_cb(TimerHandle_t t) { (void)t; xTaskNotify(hTx, TX_REMIND, eSetBits); }

/* ------------------------------------------------------------------ outgoing frames */
static void queue_to(unsigned link, DsPacket p, int urgent)
{
    Incoming f = {.link = (uint8_t)link, .p = p};
    if (urgent) xQueueSendToFront(txUrgent, &f, 0);     /* urgent frames jump the queue */
    else xQueueSend(txNormal, &f, 0);
}
static void tx_frame(unsigned link, const DsPacket *p)
{
    uint8_t frame[DS_FRAME];
    hardware_uart(link, frame, (unsigned)ds_encode(p, frame));
}

/* ================================================================== vEventTask (6) */
static void handle_urgent(const Incoming *f)
{
    const DsPacket *p = &f->p;
    if (p->type == DS_ACK) {
        taskENTER_CRITICAL();
        if (f->link == 0) ds_ack(&fanPending, p);
        else {
            ds_ack(&alarmPending, p);
            if (p->len == 2 && p->data[0] == DS_ALARM && p->data[1]) operatorAck = 1;
        }
        taskEXIT_CRITICAL();
        if (operatorAck) xTimerStop(reminderTimer, 0);
        return;
    }
    if (f->link == 1 && p->type == DS_MQ5) {          /* gas sample: to the sensor task, no ACK */
        xQueueSend(mq5Q, p, 0);
        return;
    }
    if (f->link == 0 && p->type == DS_SAFETY && p->len >= 1) {
        safety.remote = p->data[0];
        safety.stamp = ms();
        safety.remote_valid = 1;
        if (p->data[0] & DS_FAN_ON) xEventGroupSetBits(sys, SYS_FAN_ON);
        else xEventGroupClearBits(sys, SYS_FAN_ON);
    } else if (f->link == 1 && p->type == DS_POWER && p->len >= 1) {
        powerLost = p->data[0] != 0;
        if (powerLost) xEventGroupClearBits(sys, SYS_POWER_OK);
        else xEventGroupSetBits(sys, SYS_POWER_OK);
    } else return;
    DsPacket ack = {DS_ACK, p->seq, 1, {p->type}};
    queue_to(f->link, ack, 1);
}

static void event_task(void *unused)
{
    (void)unused;
    uint8_t lastStop = 0, lastAlerts = 0;
    uint32_t lastStopSent = 0;
    for (;;) {
        uint32_t cause = 0;
        xTaskNotifyWait(0, UINT32_MAX, &cause, portMAX_DELAY);
        Incoming f;
        for (unsigned link = 0; link < 2; ++link)
            while (xMessageBufferReceive(emergency[link], &f, sizeof f, 0) == sizeof f) handle_urgent(&f);
        GasState gas = {0};
        uint8_t smoke = 0, status = 0;
        xQueuePeek(gasMail, &gas, 0);                     /* never wait at priority 6 */
        xQueuePeek(smokeMail, &smoke, 0);
        xQueuePeek(alertMail, &status, 0);
        uint32_t now = ms();
        safety.local = (uint8_t)((gas.fire ? DS_GAS : 0) | (smoke ? DS_SMOKE : 0));
        uint8_t level = ds_fire(&safety, now, REMOTE_TTL_MS);
        uint8_t localStop = (safety.remote & DS_LOCAL_STOP) && safety.remote_valid &&
                            now - safety.stamp < REMOTE_TTL_MS;
        uint8_t stop = (level == DS_FIRE) || localStop;
        if (stop != lastStop || (stop && now - lastStopSent >= 1000)) {
            DsPacket req = {DS_FAN_STOP, 0, 1, {stop}};
            queue_to(0, req, 1);
            lastStop = stop;
            lastStopSent = now;
        }
        uint8_t alerts = (uint8_t)(status | (powerLost ? DS_ALERT_POWER : 0) |
                                   (stop ? DS_ALERT_FIRE : (level == DS_SUSPECT ? DS_ALERT_SUSPECT : 0)));
        if (alerts != lastAlerts) {
            lastAlerts = alerts;
            xTaskNotify(hAlarm, alerts, eSetValueWithOverwrite);
        }
        (void)cause;
    }
}

/* ================================================================== vAlarmTask (7) */
static void alarm_task(void *unused)
{
    (void)unused;
    uint8_t previous = 0;
    for (;;) {
        uint32_t value = 0;
        xTaskNotifyWait(0, UINT32_MAX, &value, portMAX_DELAY);
        uint8_t alerts = (uint8_t)value;
        hardware_alarm(alerts & DS_ALERT_FIRE);            /* LD0 + PL latency counter stop */
        currentAlerts = alerts;
        operatorAck = 0;
        DsPacket p = {DS_ALARM, 0, 1, {alerts}};
        queue_to(1, p, 1);
        if (alerts) xTimerStart(reminderTimer, 0); else xTimerStop(reminderTimer, 0);
        uint8_t raised = (uint8_t)(alerts & ~previous);
        if (raised & (DS_ALERT_FIRE | DS_ALERT_SUSPECT)) {
            fireRaisedAt = ms();
            vTaskResume(hRecord);                          /* record only while alarming */
            log_msg("ALARM %s line->alarm(PL)=%u us, tick=%u ms",
                    (alerts & DS_ALERT_FIRE) ? "FIRE" : "FIRE SUSPECT",
                    (unsigned)(hardware_alarm_latency() / 100u), (unsigned)(fireRaisedAt - lastLine));
        }
        if (raised & ~(DS_ALERT_FIRE | DS_ALERT_SUSPECT)) log_msg("ALERT bits 0x%02x", alerts);
        previous = alerts;
    }
}

/* ================================================================== vCommTxTask (6) */
static void comm_tx_task(void *unused)
{
    (void)unused;
    if (!hardware_setup()) { xil_printf("IRQ setup failed\r\n"); vTaskSuspend(NULL); }
    xEventGroupSync(sys, SYS_READY_COMM, SYS_READY_ALL, portMAX_DELAY);   /* start together */
    uint32_t beat = 0;
    uint8_t seq = 0;
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(5));
        uint32_t now = ms();
        Incoming f;
        unsigned budget = 12;
        /* urgent queue first, then at most a few ordinary frames */
        while (budget && (xQueueReceive(txUrgent, &f, 0) == pdPASS ||
                          (budget > 8 && xQueueReceive(txNormal, &f, 0) == pdPASS))) {
            --budget;
            if (f.p.type == DS_FAN_STOP || f.p.type == DS_ALARM) {   /* need an ACK */
                f.p.seq = ++seq;
                taskENTER_CRITICAL();
                ds_offer(f.link ? &alarmPending : &fanPending, &f.p);
                taskEXIT_CRITICAL();
            } else tx_frame(f.link, &f.p);
        }
        if ((bits & TX_REMIND) && currentAlerts && !operatorAck) {
            DsPacket r = {DS_ALARM, ++seq, 1, {currentAlerts}};
            taskENTER_CRITICAL();
            ds_offer(&alarmPending, &r);
            taskEXIT_CRITICAL();
        }
        for (unsigned link = 0; link < 2; ++link) {
            DsPending *slot = link ? &alarmPending : &fanPending;
            taskENTER_CRITICAL();
            int due = ds_due(slot, now, ACK_MS, ACK_TRIES);
            DsPacket copy = slot->packet;
            taskEXIT_CRITICAL();
            if (due > 0) tx_frame(link, &copy);
        }
        if (now - beat >= HEARTBEAT_MS) {
            DsPacket heart = {DS_HEARTBEAT, ++seq, 0, {0}};
            tx_frame(1, &heart);
            tx_frame(0, &heart);
            beat = now;
        }
    }
}

/* ================================================================== vWatchdogTask (6) */
static void watchdog_task(void *unused)
{
    (void)unused;
    static const char *const names[] = {"audio", "video", "sensor", "cnn", "fusion", "rx", "display", "log"};
    uint32_t seen[8] = {0}, stuck[8] = {0};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        uint32_t now = xTaskGetTickCount();
        if (now - lastRx[0] < pdMS_TO_TICKS(LINK_TIMEOUT_MS)) xEventGroupSetBits(sys, SYS_LINK_N);
        else xEventGroupClearBits(sys, SYS_LINK_N);
        if (now - lastRx[1] < pdMS_TO_TICKS(LINK_TIMEOUT_MS)) xEventGroupSetBits(sys, SYS_LINK_U);
        else xEventGroupClearBits(sys, SYS_LINK_U);
        for (unsigned i = 0; i < 8; ++i) {
            if (alive[i] != seen[i]) { seen[i] = alive[i]; stuck[i] = 0; continue; }
            if (++stuck[i] == 20) log_msg("WATCHDOG: task %s silent for 10 s", names[i]);
        }
    }
}

/* ================================================================== vAudioTask (5) */
/* Same CNN input as the teammate's ZONE6 build checked on the board: per 1 s window the
 * microphone that is loudest in its first 4 blocks (noise floor penalised, clipping rejected,
 * mic_select.h) is resampled 15943 -> 16000 Hz. The 4 probe blocks are parked in the unused
 * tail of the window and replayed once the channel is chosen. All 3 channels of the loudest
 * blocks go to zone.h for the position. */
static Selector selector;
static volatile uint8_t micChoice;
static volatile uint32_t windowPeak;                 /* 24-bit peak of the chosen mic in the window */
_Static_assert(CNN_SAMPLES - PROBE * N * CH > PROBE * N + 8, "probe blocks overlap the resampler");

static void audio_task(void *unused)
{
    (void)unused;
    unsigned bank = 0, count = 0, phase = 0, probe = 0;
    int capturing = 0, havePrevious = 0;
    int32_t previous = 0;
    uint32_t peak = 0;
    int16_t *park = window + CNN_SAMPLES - PROBE * N * CH;
    xEventGroupSync(sys, SYS_READY_AUDIO, SYS_READY_ALL, portMAX_DELAY);
    hardware_dma_begin(0, audioBanks[0], sizeof audioBanks[0]);
    for (;;) {
        if (dma_wait(0, audioBanks[bank], sizeof audioBanks[0], 160) != 1) {
            ++audioLost;
            count = phase = probe = 0; peak = 0; havePrevious = 0;
            if (capturing) { capturing = 0; xSemaphoreGive(cnnSlots); }
            hardware_dma_abort(0);
            hardware_dma_begin(0, audioBanks[bank], sizeof audioBanks[0]);
            continue;
        }
        const int32_t (*block)[3] = audioBanks[bank];
        bank ^= 1u;
        hardware_dma_begin(0, audioBanks[bank], sizeof audioBanks[0]);   /* keep the PL FIFO draining */
        ++alive[W_AUDIO];

        LevelRecord rec = {ms(), {0, 0, 0}};
        int32_t blockPeak = 0;
        for (unsigned i = 0; i < AUDIO_FRAMES; ++i)
            for (unsigned ch = 0; ch < 3; ++ch) {
                int32_t s = block[i][ch], a = s < 0 ? -s : s;
                if (a > blockPeak) blockPeak = a;
                if ((uint32_t)(a >> 8) > rec.peak[ch]) rec.peak[ch] = (uint16_t)(a >> 8);
            }
        if (blockPeak > SOUND_LEVEL) lastSoundMs = rec.ms;
        if (blockPeak > levelPeak) levelPeak = blockPeak;
        xStreamBufferSend(levelStream, &rec, sizeof rec, 0);

        if (!capturing && (CNN_CONTINUOUS || blockPeak > ONSET_LEVEL)) {
            capturing = xSemaphoreTake(cnnSlots, 0) == pdTRUE;     /* counting semaphore: CNN slots */
            if (!capturing) ++skippedBlocks;
        }
        if (!capturing) continue;
        if (!probe && !count) { zone_clear(); memset(&selector.early, 0, sizeof selector.early); }

        Meter meter = measure(block);
        uint32_t common = meter.level[0];
        for (int c = 1; c < 3; ++c) if (meter.level[c] < common) common = meter.level[c];
        if (!meter.clip[0] && !meter.clip[1] && !meter.clip[2]) zone_keep(block, common);
        int replay = probe < PROBE;
        if (replay) {
            for (unsigned i = 0; i < N; ++i)
                for (unsigned c = 0; c < CH; ++c) park[(probe * N + i) * CH + c] = (int16_t)(block[i][c] >> 8);
            add_meter(&selector.early, &meter);
            if (++probe == PROBE) micChoice = (uint8_t)choose(&selector);
        }
        update_floor(&selector, &meter);
        if (probe < PROBE) continue;
        unsigned mic = micChoice;
        for (unsigned i = 0; i < (replay ? PROBE * N : N) && capturing; ++i) {
            int32_t sample = replay ? (int32_t)park[i * CH + mic] * 256 : block[i][mic];
            uint32_t a = sample < 0 ? (uint32_t)-sample : (uint32_t)sample;
            if (a > peak) peak = a;
            if (havePrevious) {
                while (phase < 3136 && count < CNN_SAMPLES) {
                    int32_t v = previous + (int32_t)(((int64_t)sample - previous) * phase / 3136);
                    window[count++] = (int16_t)(v >> 8);
                    phase += 3125;
                }
                phase -= 3136;
            }
            previous = sample;
            havePrevious = 1;
            if (count == CNN_SAMPLES) {
                windowPeak = peak;
                capturing = havePrevious = 0;
                count = phase = probe = 0; peak = 0;
                xSemaphoreGive(windowReady);
            }
        }
    }
}

/* ================================================================== vVideoTask (5) */
/* v4.1: frame for the viewer = rounded mean of every 4 FIFO bytes (38,400 B): a quarter of the
 * UART time; the viewer's default image method (avg4) already used 4-byte means */
static void snap_from_full(const uint8_t *raw, uint8_t *out)
{
    for (unsigned i = 0; i < CAM_SNAP_BYTES; ++i) {
        const uint8_t *q = raw + 4u * i;
        out[i] = (uint8_t)(((unsigned)q[0] + q[1] + q[2] + q[3] + 2u) >> 2);
    }
}

/* v4: the same arithmetic as the PL robust mode (rtl/camera_axis.v, avg_mode): output byte i is
 * the rounded mean of FIFO bytes 8i..8i+7, so vision.c gets exactly the input it was tuned on */
static void robust_from_full(const uint8_t *raw, uint8_t *out)
{
    for (unsigned i = 0; i < CAM_BYTES; ++i) {
        const uint8_t *q = raw + 8u * i;
        out[i] = (uint8_t)(((unsigned)q[0] + q[1] + q[2] + q[3] + q[4] + q[5] + q[6] + q[7] + 4u) >> 3);
    }
}

/* v5: tiny string builders for the cards log line (no snprintf on task stacks) */
static unsigned put_str(char *b, unsigned n, unsigned size, const char *s)
{
    while (*s && n + 1 < size) b[n++] = *s++;
    b[n] = 0;
    return n;
}
static unsigned put_uns(char *b, unsigned n, unsigned size, unsigned v)
{
    char r[12];
    unsigned k = 0;
    do { r[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k && n + 1 < size) b[n++] = r[--k];
    b[n] = 0;
    return n;
}
static uint32_t rd32le(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }   /* v5 */

/* v5: exposure lock. OV7670 COM8 (0x13) bit0 AEC, bit2 AGC. first = 1: the fixed V5_EXPOSURE /
 * V5_GAIN (boot, after a re-init); first = 0: keep what the sensor has now ('g' again). */
static void exposure_set(int lock, int first)
{
    uint8_t com8 = 0, com1 = 0, aechh = 0;
    if (!hardware_camera_read(0x13, &com8)) { log_msg("camera: exposure SCCB read failed"); return; }
    if (!lock) {
        hardware_camera_reg(0x13, (uint8_t)(com8 | 0x05u));
        log_msg("camera: auto exposure + gain");
        return;
    }
    hardware_camera_reg(0x13, (uint8_t)(com8 & (uint8_t)~0x05u));
    if (first && hardware_camera_read(0x04, &com1) && hardware_camera_read(0x07, &aechh)) {
        hardware_camera_reg(0x00, V5_GAIN);
        hardware_camera_reg(0x04, (uint8_t)((com1 & ~3u) | (V5_EXPOSURE & 3u)));
        hardware_camera_reg(0x10, (uint8_t)((V5_EXPOSURE >> 2) & 0xffu));
        hardware_camera_reg(0x07, (uint8_t)((aechh & ~0x3fu) | ((V5_EXPOSURE >> 10) & 0x3fu)));
    }
    uint8_t g = 0, a = 0, c1 = 0, hh = 0;
    hardware_camera_read(0x00, &g); hardware_camera_read(0x10, &a);
    hardware_camera_read(0x04, &c1); hardware_camera_read(0x07, &hh);
    log_msg("camera: exposure LOCKED exp=0x%x gain=0x%x", (unsigned)(((hh & 0x3fu) << 10) | ((unsigned)a << 2) | (c1 & 3u)), (unsigned)g);
}

static void video_task(void *unused)
{
    (void)unused;
    static Scene scene;
    uint8_t smoke = 0;
#ifdef portTASK_USES_FLOATING_POINT
    portTASK_USES_FLOATING_POINT();
#endif
    unsigned scratchBytes;
    void *scratch = cnn_scratch(&scratchBytes);
    configASSERT(scratchBytes >= CAM_BYTES + VISION_TEMP_BYTES);
    xEventGroupSync(sys, SYS_READY_VIDEO, SYS_READY_ALL, portMAX_DELAY);
    int cam = 0;
    uint32_t lastVision = 0;                                   /* v4.3 */
    struct { uint32_t n, nv, cap, snap, lock, vis, since, plWait, drop, bad; uint8_t cardMask; } st = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff};
    for (unsigned tries = 0; tries < 3 && !cam; ++tries)
        cam = hardware_camera_init() && hardware_camera_reg(0x11, V5_CLKRC);   /* v5: slow PCLK for camera_direct */
    if (cam) xEventGroupSetBits(sys, SYS_CAM_OK);
    else log_msg("camera: no answer on SCCB (PID != 0x76), video task idles");
    /* v4: full frame, no average; v4.2: RCK half period chosen at run time ('k') */
    for (;;) {
        /* plain delay, not DelayUntil: a slow or failed frame (400 ms timeout) must still leave
         * a gap after the mutex is given back, otherwise this task (5) takes it again before
         * the waiting CNN task (4) ever runs - found on the board: CNN runs = 0 */
        vTaskDelay(pdMS_TO_TICKS(camPeriods[camPeriodIdx]));   /* v4.2: 'j' */
        ++alive[W_VIDEO];
        /* board 2026-12-13: system froze ~6 s after boot inside this task (tick stopped, core
         * could not be halted) after a few camera frame timeouts -> camera off by default */
        if (!cam || !cameraOn) continue;
        /* v4.3 run-time sensor settings (SCCB from this task only) */
        if (camQuality != camQualityApplied) {                 /* 'q': full re-init with / without the preset */
            int ok = hardware_camera_init2(camQuality) && hardware_camera_reg(0x11, V5_CLKRC);   /* v5 */
            camQualityApplied = camQuality;
            camPatternApplied = 0; camBrightApplied = 0;       /* the reset cleared them */
            camLockApplied = 0xff;                             /* v5: the reset turned AEC/AGC on again */
            log_msg(!ok ? "camera re-init failed" : camQuality ? "camera quality preset ON" : "camera quality preset OFF (v3 table)");
        }
        if (camPattern != camPatternApplied) {                 /* 'x': 0x70 bit 7 = 8-bar colour bar */
            hardware_camera_reg(0x70, camPattern ? 0xba : 0x3a);
            camPatternApplied = camPattern;
            log_msg(camPattern ? "camera test pattern (colour bars) ON" : "camera test pattern OFF");
        }
        if (camLock != camLockApplied) {                       /* v5 'g' (boot: fixed values) */
            exposure_set(camLock, camLockApplied == 0xff);
            camLockApplied = camLock;
        }
        if (camBright != camBrightApplied) {                   /* 'e': brightness */
            hardware_camera_reg(0x55, brightRegs[camBright + 2]);
            camBrightApplied = camBright;
            log_msg("camera brightness %d", (int)camBright);
        }
        /* v5: camera_direct.v (no FIFO). ctl bit2 = 0: Y on the even bytes (camdirect, board 19:33) */
        uint8_t *frame = (uint8_t *)scratch;
        (void)frame;
        /* v4.4: never request while the PL camera FSM is still busy (status bit 0) */
        if (Xil_In32(DS_GPIO + 8u) & 1u) {
            uint32_t w0 = ms();
            while ((Xil_In32(DS_GPIO + 8u) & 1u) && ms() - w0 < 4000u) vTaskDelay(1);
            ++st.plWait;
            if (Xil_In32(DS_GPIO + 8u) & 1u) continue;
        }
        uint32_t t0 = ms(), t1, t2, t3 = 0, t4 = 0;
        int didVision = 0;
        {
            memset(camRaw + V5_Y_BYTES, 0, 16);                /* trailer must come from this frame */
            Xil_DCacheFlushRange((INTPTR)(camRaw + V5_Y_BYTES), 64);
            hardware_dma_begin(1, camRaw, V5_DMA_BYTES);
            hardware_camera_request(0);
            if (dma_wait(1, camRaw, V5_DMA_BYTES, V5_DMA_MS) != 1) {
                ++videoDropped;
                ++st.drop;
                uint32_t w0 = ms();
                while ((Xil_In32(DS_GPIO + 8u) & 1u) && ms() - w0 < 4000u) vTaskDelay(1);   /* PL pads out (3 s watchdog) */
                hardware_dma_abort(1);
                continue;
            }
            t1 = ms();
            const uint8_t *tr = camRaw + V5_Y_BYTES;
            uint32_t w1 = rd32le(tr + 4), w2 = rd32le(tr + 8), w3 = rd32le(tr + 12);
            if (rd32le(tr) != V5_MAGIC || (w1 & 0x3ffu) != 240u || (w2 & 0x7ffu) != 640u ||
                ((w2 >> 16) & 0x7ffu) != 640u || (w3 & 7u) || (w1 >> 31)) {
                ++st.bad;                                      /* not a clean frame: no labels from it */
                continue;
            }
            if (!snapFull && rawStream) {                      /* viewer: 2-pixel means, 160 per line */
                for (unsigned i = 0; i < CAM_SNAP_BYTES; ++i)
                    camSnap[i] = (uint8_t)(((unsigned)camRaw[2u * i] + camRaw[2u * i + 1u] + 1u) >> 1);
                snapFull = 1;
            }
            t2 = ms();
            if (t2 - lastVision >= LABEL_PERIOD_MS) {          /* v5: number cards instead of vision.c */
                t3 = ms();
                int n = label_find(camRaw, 320, 320, 240, cardFound, LF_MAX_LABELS);
                CardScene cs;
                cs.t_ms = ms();
                cs.n = 0;
                for (int i = 0; i < n; ++i) {
                    if (!cardFound[i].number) continue;        /* paper without a readable digit */
                    CardPos *c = &cs.card[cs.n++];
                    c->number = (uint8_t)cardFound[i].number;
                    c->conf_pct = (uint8_t)(cardFound[i].conf * 100.0f + 0.5f);
#if V5_IMAGE_X_IS_BOX_Y
                    /* v5: image x = box Y (M1 left -> M2 right), image y = box X (M1/M2 top -> M3 bottom) */
                    c->x_cm = (cardFound[i].cy + 0.5f) * BOX_X_CM / 240.0f;
                    c->y_cm = (cardFound[i].cx + 0.5f) * BOX_Y_CM / 320.0f;
#else
                    float px = CAM_FLIP_X ? 319.0f - cardFound[i].cx : cardFound[i].cx;
                    float py = CAM_FLIP_Y ? 239.0f - cardFound[i].cy : cardFound[i].cy;
                    c->x_cm = (px + 0.5f) * BOX_X_CM / 320.0f;    /* same pixel -> cm as vision.c */
                    c->y_cm = (py + 0.5f) * BOX_Y_CM / 240.0f;
#endif
                }
                if (xSemaphoreTake(cardLock, pdMS_TO_TICKS(50)) == pdTRUE) {
                    cards = cs;
                    xSemaphoreGive(cardLock);
                }
                t4 = ms();
                lastVision = t2;
                didVision = 1;
                /* log the cards when the set of numbers changes */
                uint8_t mask = 0;
                for (unsigned i = 0; i < cs.n; ++i) mask |= (uint8_t)(1u << (cs.card[i].number & 7u));
                if (mask != st.cardMask) {
                    st.cardMask = mask;
                    char txt[72];                              /* no snprintf: small stack (see format()) */
                    unsigned u = 0;
                    u = put_str(txt, u, sizeof txt, "cards No.@x,y cm:");   /* LogMsg is 72 chars */
                    for (unsigned i = 0; i < cs.n; ++i) {
                        u = put_str(txt, u, sizeof txt, " ");
                        u = put_uns(txt, u, sizeof txt, cs.card[i].number);
                        u = put_str(txt, u, sizeof txt, "@");
                        u = put_uns(txt, u, sizeof txt, (unsigned)(cs.card[i].x_cm + 0.5f));
                        u = put_str(txt, u, sizeof txt, ",");
                        u = put_uns(txt, u, sizeof txt, (unsigned)(cs.card[i].y_cm + 0.5f));
                    }
                    if (!cs.n) u = put_str(txt, u, sizeof txt, " none");
                    log_msg("%s", txt);
                }
            }
        }
        ++videoFrames;
        /* v4.3: stage times (ms) summed, reported every CAM_STATS_MS */
        st.n++; st.cap += t1 - t0; st.snap += t2 - t1;
        if (didVision) { st.nv++; st.lock += t3 - t2; st.vis += t4 - t3; }
        if (t2 - st.since >= CAM_STATS_MS) {
            if (st.n) log_msg("cam %u fr/%us cap %u | cards x%u %u ms | drop %u bad %u plwait %u",
                              st.n, (unsigned)((t2 - st.since) / 1000u), st.cap / st.n,
                              st.nv, st.nv ? st.vis / st.nv : 0u, st.drop, st.bad, st.plWait);
            uint8_t keepMask = st.cardMask;
            memset(&st, 0, sizeof st);
            st.cardMask = keepMask;
            st.since = t2;
        }
        (void)didVision; (void)scene; (void)smoke;               /* v5: vision.c (scene, camera smoke) not run */
    }
}

/* ================================================================== vSensorTask (5) */
/* MQ-5 is read by the Uno (A2, every 250 ms) and arrives as DS_MQ5 frames. Hysteresis
 * 484/427 (mq5.h); a reading older than 1.5 s is not trusted and is not counted as gas. */
static void sensor_task(void *unused)
{
    (void)unused;
    Mq5Reading reading = {0};
    GasState g = {0, 0, 0};
    for (;;) {
        DsPacket p;
        if (xQueueReceive(mq5Q, &p, pdMS_TO_TICKS(100)) == pdPASS) mq5_receive(&reading, &p, ms());
        ++alive[W_SENSOR];
        uint8_t valid = (uint8_t)mq5_fresh(&reading, ms());
        uint8_t fire = (uint8_t)(valid && reading.active);
        uint8_t changed = fire != g.fire;
        if (valid != g.valid) log_msg("MQ-5 %s", valid ? "samples arriving" : "no fresh sample for 1.5 s");
        g.fire = fire; g.valid = valid; g.raw = reading.raw;
        xQueueOverwrite(gasMail, &g);
        if (changed) xTaskNotify(hEvent, EV_GAS, eSetBits);
    }
}

/* ================================================================== vCoughAITask (4) */
static volatile uint8_t zoneLayout, calibrate;      /* index into zone_layouts, 'l' key */
static volatile uint8_t cnnLog = 1;                  /* 'p' key: one event line per CNN window */
static volatile ZoneResult lastZone;
static volatile uint32_t lastZoneMs;
static volatile uint8_t lastZoneCough;

static void cough_task(void *unused)
{
    (void)unused;
#ifdef portTASK_USES_FLOATING_POINT
    portTASK_USES_FLOATING_POINT();
#endif
    for (;;) {
        xSemaphoreTake(windowReady, portMAX_DELAY);
        xSemaphoreTake(bigLock, portMAX_DELAY);                 /* CNN uses the big scratch */
        uint32_t t0 = hardware_time();
        float p = cough_probability(window);
        lastProbX100 = (uint32_t)(p * 100.0f);
        int cough = p >= CNN_THRESHOLD;
        CoughEvent e = {ms(), p, -1, -1, 0, 0};
        /* zone only for a cough; calibration mode ('l') also for any loud window */
        static const char *const why[] = {"", "LOW_PEAK", "NO_COMMON", "WEAK", "CLOSE"};
        int zoned = 0;
        ZoneResult z = {0};
        if (cough || (calibrate && windowPeak > ZONE_MIN_PEAK)) {
            const uint8_t *lay = zone_layouts[zoneLayout];
            z = zone_classify(lay[0], lay[1], windowPeak);
            lastZone = z; lastZoneMs = e.ms; lastZoneCough = (uint8_t)cough;
            if (z.first && z.reason == ZR_OK) { e.x = z.x; e.y = z.y; e.located = z.first; }
            zoned = 1;
        }
        /* debugging line per window: CNN score, chosen mic, peak, and the zone if computed */
        if (cnnLog) {
            unsigned pct = (unsigned)(p * 100.0f + 0.5f), mic = micChoice + 1u, pk = (unsigned)windowPeak;
            if (!zoned) log_msg("CNN %u%% %s M%u peak %u", pct, cough ? "COUGH" : "-", mic, pk);
            else if (z.reason) log_msg("CNN %u%% %s M%u peak %u zone ? %s (%u/%u %d/%d)", pct, cough ? "COUGH" : "sound",
                                       mic, pk, why[z.reason < 5 ? z.reason : 0], z.first, z.second, z.score, z.runner);
            else log_msg("CNN %u%% %s M%u peak %u zone %u (2nd %u %d/%d)", pct, cough ? "COUGH" : "sound",
                         mic, pk, z.first, z.second, z.score, z.runner);
        }
        if (cough) xQueueSend(coughQ, &e, 0);
        cnnMs = (hardware_time() - t0) / 100000u;
        xSemaphoreGive(bigLock);
        ++cnnRuns;
        ++alive[W_CNN];
        xSemaphoreGive(cnnSlots);                              /* window + zone slices free again */
    }
}

/* ================================================================== vFusionTask (4) */
typedef struct { uint8_t id; uint8_t n; uint32_t t[COUGH_PER_MIN]; } CoughLog;

static void fusion_task(void *unused)
{
    (void)unused;
    static CoughLog logs[ZONE_MAX + 1];                  /* per zone, [0] = zone unknown */
    static Scene scene;
    uint32_t diseaseUntil = 0, fanOffSince = ms();
    uint8_t status = 0xff, diseaseZone = 0, layoutSeen = 0;
#ifdef portTASK_USES_FLOATING_POINT
    portTASK_USES_FLOATING_POINT();
#endif
    for (;;) {
        QueueSetMemberHandle_t who = xQueueSelectFromSet(fusionSet, pdMS_TO_TICKS(200));
        uint32_t now = ms();
        ++alive[W_FUSION];
        if (who == sceneMail) xQueueReceive(sceneMail, &scene, 0);
        else if (who == fusionQ) {
            FusionMsg m;
            if (xQueueReceive(fusionQ, &m, 0) == pdPASS) {
                if (m.kind == 1) { motorDeci = m.a; airDeci = m.b; humidDeci = m.c; }
                else if (m.kind == 2) waterLow = m.a != 0;
            }
        } else if (who == coughQ) {
            CoughEvent e;
            if (xQueueReceive(coughQ, &e, 0) == pdPASS) {
                /* e.located = zone number (0 = unknown). Count per zone; a camera pig near the
                 * best point of the zone is named too (camera optional, reference only). */
                if (zoneLayout != layoutSeen) { memset(logs, 0, sizeof logs); layoutSeen = zoneLayout; }
                uint8_t zone = e.located <= ZONE_MAX ? e.located : 0, pig = 0;
                float bd = COUGH_MATCH_CM;
                /* v5: the number card nearest to the cough position (camera cards, at most
                 * LABEL_STALE_MS old); none -> the cough is reported without a number */
                if (zone && xSemaphoreTake(cardLock, pdMS_TO_TICKS(20)) == pdTRUE) {
                    CardScene cs = cards;
                    xSemaphoreGive(cardLock);
                    if (cs.n && now - cs.t_ms <= LABEL_STALE_MS)
                        for (unsigned i = 0; i < cs.n; ++i) {
                            float d = hypotf(cs.card[i].x_cm - e.x, cs.card[i].y_cm - e.y);
                            if (d < bd) { bd = d; pig = cs.card[i].number; }
                        }
                }
                CoughLog *l = &logs[zone];
                l->id = zone;
                l->t[l->n % COUGH_PER_MIN] = now;
                ++l->n;
                unsigned recent = 0;
                for (unsigned k = 0; k < COUGH_PER_MIN && k < l->n; ++k) if (now - l->t[k] < COUGH_WINDOW_MS) ++recent;
                if (zone && recent >= COUGH_PER_MIN) { diseaseUntil = now + DISEASE_HOLD_MS; diseaseZone = zone; }
                lastCough = e;
                if (!zone) log_msg("COUGH p=%u%% zone unknown", (unsigned)(e.p * 100));
                else if (pig) log_msg("COUGH zone %u (pig No.%u) p=%u%% (%u in 15 s)", zone, pig,
                                      (unsigned)(e.p * 100), recent);
                else log_msg("COUGH zone %u p=%u%% (%u in 15 s)", zone, (unsigned)(e.p * 100), recent);
            }
        }
        LevelRecord rec;                                      /* drain audio levels */
        while (xStreamBufferReceive(levelStream, &rec, sizeof rec, 0) == sizeof rec) {}
        EventBits_t bits = xEventGroupGetBits(sys);
        uint8_t s = 0;
        if (bits & SYS_FAN_ON) {
            fanOffSince = now;
            if (now - lastSoundMs > FAN_SILENT_MS) s |= DS_ALERT_FAN;      /* fan on but silent */
        } else if (now - fanOffSince >= VENT_OFF_MS) s |= DS_ALERT_VENT;
        if (airDeci > AIR_HOT_DECI && !(bits & SYS_FAN_ON)) s |= DS_ALERT_VENT;
        if (waterLow) s |= DS_ALERT_WATER;
        for (unsigned i = 0; i < scene.count; ++i) if (scene.pigs[i].immobile) s |= DS_ALERT_IMMOBILE;
        if ((int32_t)(diseaseUntil - now) > 0) s |= DS_ALERT_COUGH;
        if (s != status) {
            if ((s & DS_ALERT_COUGH) && !(status & DS_ALERT_COUGH))
                log_msg("DISEASE suspected: zone %u coughed %d times in 15 s", diseaseZone, COUGH_PER_MIN);
            status = s;
            xQueueOverwrite(alertMail, &status);
            xTaskNotify(hEvent, EV_RECHECK, eSetBits);
        }
    }
}

/* ================================================================== vCommRxTask (3) */
static void comm_rx_task(void *unused)
{
    (void)unused;
    uint8_t manualFan = 1;
    for (;;) {
        Incoming f;
        ++alive[W_RX];
        if (xQueueReceive(ordinary, &f, pdMS_TO_TICKS(200)) != pdPASS) continue;
        const DsPacket *p = &f.p;
        if (f.link == 1 && p->type == DS_MANUAL && p->len >= 1) {      /* Uno long press -> Nucleo */
            manualFan = !(xEventGroupGetBits(sys) & SYS_FAN_ON);
            DsPacket relay = {DS_MANUAL, 0, 1, {manualFan}};
            queue_to(0, relay, 0);
            log_msg("manual ventilation from Uno -> fan %s", manualFan ? "ON" : "OFF");
        } else if (f.link == 1 && p->type == DS_WATER && p->len >= 1) {
            if (p->len >= 3) { waterRaw = (uint16_t)(p->data[1] | (p->data[2] << 8)); waterRawMs = ms(); }
            FusionMsg m = {2, p->data[0], 0, 0};
            xQueueSend(fusionQ, &m, 0);
        } else if (f.link == 0 && p->type == DS_ENV && p->len >= 7) {
            FusionMsg m = {1,
                (p->data[0] & 1) ? (int16_t)(p->data[1] | (p->data[2] << 8)) : (int16_t)-1000,
                (p->data[0] & 2) ? (int16_t)(p->data[3] | (p->data[4] << 8)) : (int16_t)-1000,
                (p->data[0] & 2) ? (int16_t)(p->data[5] | (p->data[6] << 8)) : (int16_t)-1};
            xQueueSend(fusionQ, &m, 0);
        }
    }
}

/* ================================================================== vDisplayTask (2) */
/* Console protocol (PS UART1, 115200). Viewer mode (default) sends binary frames to
 * tools/donsa_viewer.py:  0xA5 0x5A | type | len16 LE | payload | sum8 of type..payload
 *   'S' status (1 s), 'V' 80x60 camera grid (every VIEW_FRAME_MS), 'E' event text.
 * Keys: t = text mode <-> viewer mode, b = relearn floor, r = ASCII snapshot (text mode). */
#define VIEW_FRAME_MS 1000         /* 4.8 KB at 115200 = 0.42 s of UART: keep display CPU < 50 % */
static TaskStatus_t statusTable[16];
static uint32_t prevRun[16];
static TaskHandle_t prevHandle[16];

/* v4.1: console output at 2 Mbaud. When the 64-byte TX FIFO is full the task sleeps until the
 * FIFO-empty interrupt (64 bytes = 0.32 ms at 2 Mbaud, shorter than a 1 ms tick, so the v4.0
 * vTaskDelay(1) capped the rate at ~64 KB/s). Falls back to vTaskDelay(1) if the IRQ is not set
 * up. Task context only; callers hold printLock. */
#define DS_UART_CR      0x00u
#define DS_UART_IER     0x08u
#define DS_UART_IDR     0x0Cu
#define DS_UART_ISR     0x14u
#define DS_IXR_TXEMPTY  0x08u
#define DS_UART_BAUDGEN 0x18u
#define DS_UART_SR      0x2Cu
#define DS_UART_FIFO    0x30u
#define DS_UART_BAUDDIV 0x34u
#define DS_SR_TXEMPTY   0x08u
#define DS_SR_TXFULL    0x10u
static volatile TaskHandle_t txWaiter;  /* task sleeping in console_put */
static uint8_t txIrqOk;                 /* FIFO-empty interrupt installed */
static void console_tx_irq(void *unused)
{
    (void)unused;
    const uint32_t base = XPAR_UART1_BASEADDR;
    Xil_Out32(base + DS_UART_IDR, DS_IXR_TXEMPTY);           /* one shot: console_put re-arms */
    Xil_Out32(base + DS_UART_ISR, Xil_In32(base + DS_UART_ISR));
    BaseType_t woken = pdFALSE;
    if (txWaiter) vTaskNotifyGiveFromISR(txWaiter, &woken);
    portYIELD_FROM_ISR(woken);
}
/* called once from the display task (scheduler running), same pattern as hardware_setup() */
static void console_tx_irq_init(void)
{
    const uint16_t spi = (uint16_t)(DS_IRQ_UART1 - 32u);
    Xil_Out32(XPAR_UART1_BASEADDR + DS_UART_IDR, 0xFFFFFFFFu);
    if (xPortInstallInterruptHandler(spi, console_tx_irq, NULL) != pdPASS) return;
    XScuGic_SetPriTrigTypeByDistAddr(DS_GIC_DIST, DS_IRQ_UART1, 0xa0, 1);   /* level high */
    vPortEnableInterrupt(spi);
    txIrqOk = 1;
}
static void console_put(uint8_t c)
{
    const uint32_t base = XPAR_UART1_BASEADDR;
    while (Xil_In32(base + DS_UART_SR) & DS_SR_TXFULL) {
        if (!txIrqOk) { vTaskDelay(1); continue; }
        txWaiter = xTaskGetCurrentTaskHandle();
        Xil_Out32(base + DS_UART_ISR, DS_IXR_TXEMPTY);       /* clear an old event, then arm */
        Xil_Out32(base + DS_UART_IER, DS_IXR_TXEMPTY);
        if (Xil_In32(base + DS_UART_SR) & DS_SR_TXFULL)
            ulTaskNotifyTake(pdTRUE, 2);                       /* timeout: never stuck */
        Xil_Out32(base + DS_UART_IDR, DS_IXR_TXEMPTY);
    }
    Xil_Out32(base + DS_UART_FIFO, c);
}

/* frame = header part (hlen bytes) + data part, one checksum over type, len and both parts */
static void put_frame2(uint8_t type, const uint8_t *head, unsigned hlen, const uint8_t *data, unsigned dlen)
{
    unsigned len = hlen + dlen;
    uint8_t sum = type;
    sum += (uint8_t)len; sum += (uint8_t)(len >> 8);
    xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
    console_put(0xA5); console_put(0x5A); console_put(type);
    console_put((uint8_t)(len & 0xff)); console_put((uint8_t)(len >> 8));
    for (unsigned k = 0; k < hlen; ++k) { console_put(head[k]); sum += head[k]; }
    for (unsigned k = 0; k < dlen; ++k) { console_put(data[k]); sum += data[k]; }
    console_put(sum);
    xSemaphoreGiveRecursive(printLock);
}
static void put_frame(uint8_t type, const uint8_t *data, unsigned len) { put_frame2(type, NULL, 0, data, len); }

/* PS UART1 baud: ref 100 MHz (ps7_init: IO PLL 1000 MHz / 10; v3 115200 = 100 MHz / (124 * 7)),
 * baud = ref / (CD * (BDIV + 1)). 2,000,000 -> CD 10, BDIV 4 (exact); 921600 -> CD 18, BDIV 5 (+0.47 %).
 * Called first in main(), before anything is printed. */
static uint32_t consoleBaud = CONSOLE_BAUD;   /* v4.2: current rate ('u' toggles) */
static void console_baud(uint32_t baud)
{
    const uint32_t ref = 100000000u, base = XPAR_UART1_BASEADDR;
    uint32_t bestErr = 0xffffffffu, bestCd = 0, bestDiv = 0;
    for (uint32_t div = 4; div <= 254; ++div) {
        uint32_t step = baud * (div + 1);
        uint32_t cd = (ref + step / 2) / step;
        if (cd < 2 || cd > 65535) continue;
        uint32_t real = ref / (cd * (div + 1));
        uint32_t err = real > baud ? real - baud : baud - real;
        if (err < bestErr) { bestErr = err; bestCd = cd; bestDiv = div; }
    }
    if (!bestCd) return;
    for (uint32_t n = 0; n < 1000000u && !(Xil_In32(base + DS_UART_SR) & DS_SR_TXEMPTY); ++n) {}
    Xil_Out32(base + DS_UART_CR, 0x28u);                   /* TX_DIS | RX_DIS */
    Xil_Out32(base + DS_UART_BAUDGEN, bestCd);
    Xil_Out32(base + DS_UART_BAUDDIV, bestDiv);
    Xil_Out32(base + DS_UART_CR, 0x117u);                  /* STOPBRK | TX_EN | RX_EN | TXRST | RXRST */
}

typedef struct { uint8_t b[512]; unsigned n; } Packer;
static void pk8(Packer *p, uint32_t v) { if (p->n < sizeof p->b) p->b[p->n++] = (uint8_t)v; }
static void pk16(Packer *p, uint32_t v) { pk8(p, v); pk8(p, v >> 8); }
static void pk32(Packer *p, uint32_t v) { pk16(p, v); pk16(p, v >> 16); }
static uint32_t age(uint32_t then) { uint32_t a = ms() - then; return a > 65535u ? 65535u : a; }

static void send_status(void)
{
    static Packer p;
    Scene scene = {0};
    GasState gas = {0};
    xQueuePeek(sceneMail, &scene, 0);
    xQueuePeek(gasMail, &gas, 0);
    EventBits_t b = xEventGroupGetBits(sys);
    CoughEvent c = lastCough;
    p.n = 0;
    pk8(&p, 3);                                            /* status layout version */
    pk32(&p, ms());
    pk8(&p, currentAlerts);
    pk16(&p, (uint16_t)(b | (cameraOn ? 0x200u : 0u) | (ddrOk ? 0x400u : 0u)));   /* SYS_* bits, 0x200 camera on, 0x400 DDR (v4) */
    pk16(&p, lastRx[0] ? age(lastRx[0] * portTICK_PERIOD_MS) : 65535u);
    pk16(&p, lastRx[1] ? age(lastRx[1] * portTICK_PERIOD_MS) : 65535u);
    pk8(&p, safety.remote); pk16(&p, safety.remote_valid ? age(safety.stamp) : 65535u);
    pk8(&p, safety.local);
    pk16(&p, gas.raw); pk8(&p, gas.valid); pk8(&p, gas.fire);
    pk16(&p, (uint16_t)motorDeci); pk16(&p, (uint16_t)airDeci); pk16(&p, (uint16_t)humidDeci);
    pk8(&p, waterLow); pk8(&p, powerLost); pk8(&p, operatorAck);
    pk8(&p, scene.smoke); pk8(&p, scene.smoke_level); pk16(&p, scene.line_x100); pk16(&p, scene.motion_cells);
    pk8(&p, scene.count);
    for (unsigned i = 0; i < MAX_PIGS; ++i) {
        const Pig *g = &scene.pigs[i];
        pk8(&p, i < scene.count ? g->id : 0); pk8(&p, i < scene.count ? g->immobile : 0);
        pk8(&p, (uint32_t)(g->x_cm * 4.0f)); pk8(&p, (uint32_t)(g->y_cm * 4.0f));
    }
    pk32(&p, videoFrames); pk32(&p, videoDropped + videoBusy);
    pk32(&p, audioLost); pk32(&p, (uint32_t)levelPeak); levelPeak = 0;
    pk32(&p, cnnRuns); pk16(&p, cnnMs); pk8(&p, lastProbX100);
    pk16(&p, c.ms ? age(c.ms) : 65535u); pk8(&p, (uint32_t)(c.p * 100.0f));
    pk8(&p, c.located); pk8(&p, (uint32_t)(c.x * 4.0f)); pk8(&p, (uint32_t)(c.y * 4.0f));
    {   /* v3: zone result of the last classified window (cough, or any sound in calibration) */
        ZoneResult z = lastZone;
        const uint8_t *lay = zone_layouts[zoneLayout];
        pk8(&p, lay[0]); pk8(&p, lay[1]); pk8(&p, calibrate); pk8(&p, micChoice);
        pk16(&p, lastZoneMs ? age(lastZoneMs) : 65535u); pk8(&p, lastZoneCough);
        pk8(&p, z.first); pk8(&p, z.second); pk8(&p, z.reason); pk8(&p, z.used);
        pk16(&p, (uint16_t)z.score); pk16(&p, (uint16_t)z.runner);
        pk8(&p, (uint32_t)(z.x * 4.0f)); pk8(&p, (uint32_t)(z.y * 4.0f));
        pk32(&p, windowPeak);
    }
    pk32(&p, xPortGetFreeHeapSize()); pk32(&p, xPortGetMinimumEverFreeHeapSize());
    pk32(&p, isrErrors);
    /* tasks: base and current priority (mutex inheritance shows as current > base), CPU %
     * over the last period, state, stack high-water mark in words */
    uint32_t total = 0;
    UBaseType_t n = uxTaskGetSystemState(statusTable, 16, &total);
    uint32_t sumDelta = 0, delta[16];
    for (UBaseType_t i = 0; i < n; ++i) {
        uint32_t prev = 0;
        for (unsigned k = 0; k < 16; ++k) if (prevHandle[k] == statusTable[i].xHandle) { prev = prevRun[k]; break; }
        delta[i] = statusTable[i].ulRunTimeCounter - prev;
        sumDelta += delta[i];
    }
    pk8(&p, n);
    for (UBaseType_t i = 0; i < n; ++i) {
        const TaskStatus_t *t = &statusTable[i];
        for (unsigned k = 0; k < 8; ++k) {
            char ch = t->pcTaskName[k];
            pk8(&p, (uint8_t)ch);
            if (!ch) { for (++k; k < 8; ++k) pk8(&p, 0); break; }
        }
        pk8(&p, t->uxBasePriority); pk8(&p, t->uxCurrentPriority);
        pk8(&p, sumDelta ? (uint32_t)((uint64_t)delta[i] * 200u / sumDelta) : 0);   /* half percent */
        pk8(&p, t->eCurrentState); pk16(&p, t->usStackHighWaterMark);
        prevHandle[i] = t->xHandle; prevRun[i] = t->ulRunTimeCounter;
    }
    /* 2026-12-15: water level after the task table (old viewers stop reading before it);
     * 0xffff = no DS_WATER level from the Uno in the last 3 s */
    pk16(&p, (waterRaw <= 1023u && ms() - waterRawMs < 3000u) ? waterRaw : 0xffffu);
    put_frame('S', p.b, p.n);
}

static void print_text_status(void)
{
    GasState gas = {0};
    Scene scene = {0};
    xQueuePeek(gasMail, &gas, 0);
    xQueuePeek(sceneMail, &scene, 0);
    EventBits_t b = xEventGroupGetBits(sys);
    xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
    print_prefix();
    xil_printf("alerts=0x%02x fan=%u linkN=%u linkU=%u cam=%u | mq5=%u valid=%u gas=%u | motor=%d air=%d hum=%d\r\n",
               currentAlerts, !!(b & SYS_FAN_ON), !!(b & SYS_LINK_N), !!(b & SYS_LINK_U), !!(b & SYS_CAM_OK),
               gas.raw, gas.valid, gas.fire, motorDeci, airDeci, humidDeci);
    xil_printf("           pigs=%u smoke=%u line=%u | cnn=%u (%u ms) skip=%u | video=%u drop=%u | audio_err=%u peak=%d\r\n",
               scene.count, scene.smoke_level, scene.line_x100, (unsigned)cnnRuns, (unsigned)cnnMs,
               (unsigned)skippedBlocks, (unsigned)videoFrames, (unsigned)(videoDropped + videoBusy),
               (unsigned)audioLost, (int)levelPeak);
    levelPeak = 0;
    xSemaphoreGiveRecursive(printLock);
}

static void update_hdmi(void)
{
    uint8_t alerts = currentAlerts;
    Scene scene;
    int haveScene = xQueuePeek(sceneMail, &scene, 0) == pdPASS;
    const uint8_t *g = vision_grid();
    CoughEvent c = lastCough;
    int coughShown = c.located && ms() - c.ms < 3000;
    int cx = (int)(c.x * GRID_W / BOX_X_CM), cy = (int)(c.y * GRID_H / BOX_Y_CM);
    for (unsigned y = 0; y < GRID_H; ++y)
        for (unsigned x = 0; x < GRID_W; ++x) {
            uint8_t v = g[y * GRID_W + x];
            if (v > 253) v = 253;
            int border = x < 2 || y < 2 || x >= GRID_W - 2 || y >= GRID_H - 2;
            if (border && (alerts & DS_ALERT_FIRE)) v = 255;                 /* red */
            else if (border && alerts) v = 254;                              /* magenta */
            if (haveScene)
                for (unsigned i = 0; i < scene.count; ++i) {
                    int px = (int)(scene.pigs[i].x_cm * GRID_W / BOX_X_CM);
                    int py = (int)(scene.pigs[i].y_cm * GRID_H / BOX_Y_CM);
                    int dx = (int)x - px, dy = (int)y - py;
                    if ((dx == -3 || dx == 3) && dy >= -3 && dy <= 3) v = 254;
                    if ((dy == -3 || dy == 3) && dx >= -3 && dx <= 3) v = 254;
                }
            if (coughShown && ((int)x == cx || (int)y == cy) &&
                abs((int)x - cx) <= 4 && abs((int)y - cy) <= 4) v = 255;
            hardware_display_pixel(y * GRID_W + x, v);
        }
}

static void display_task(void *unused)
{
    (void)unused;
    uint32_t lastStatus = 0, lastFrame = 0;
    unsigned rawPos = 0;                                       /* v4: bytes of camSnap already sent */
    console_tx_irq_init();                                     /* v4.1: 2 Mbaud console */
#ifdef portTASK_USES_FLOATING_POINT
    portTASK_USES_FLOATING_POINT();
#endif
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(snapFull && !textMode ? 1 : 100));   /* v4: fast while a raw frame is sent */
        ++alive[W_DISPLAY];
        while (XUartPs_IsReceiveData(XPAR_UART1_BASEADDR)) {         /* console / viewer keys */
            char key = (char)XUartPs_ReadReg(XPAR_UART1_BASEADDR, XUARTPS_FIFO_OFFSET);
            if (key == 'b') { vision_relearn(); log_msg("vision: learning the empty floor for 20 frames"); }
            else if (key == 't') { textMode ^= 1u; log_msg(textMode ? "text mode" : "viewer mode"); }
            else if (key == 'r') { dumpRequested = 1; vTaskResume(hRecord); }
            else if (key == 'p') { cnnLog ^= 1u; }
            else if (key == 'v') { cameraOn ^= 1u; log_msg(cameraOn ? "camera ON" : "camera OFF"); }
            else if (key == 'h') { rawStream ^= 1u; log_msg(rawStream ? "raw camera frames ON" : "raw camera frames OFF"); }
            else if (key == 'j') {                                   /* v4.2 */
                camPeriodIdx = (uint8_t)((camPeriodIdx + 1u) % sizeof camPeriods);
                log_msg("camera period %u ms", (unsigned)camPeriods[camPeriodIdx]);
            }
            else if (key == 'k') {
                camRckIdx = (uint8_t)((camRckIdx + 1u) % sizeof camRckHalves);
                log_msg("FIFO read clock %u kHz", 50000u / camRckHalves[camRckIdx]);
            }
            else if (key == 'q') camQuality ^= 1u;                   /* v4.3, applied by the video task */
            else if (key == 'x') camPattern ^= 1u;
            else if (key == 'e') camBright = (int8_t)(camBright >= 2 ? -2 : camBright + 1);
            else if (key == 'g') camLock ^= 1u;                      /* v5: exposure locked <-> auto (video task) */
            else if (key == 'u') {
                /* v4.2: console 4 <-> 2 Mbaud. The viewer switches its port ~0.3 s after sending 'u';
                 * the board says which rate comes next, waits, then switches (TX empty, under printLock). */
                uint32_t next = consoleBaud == CONSOLE_BAUD ? CONSOLE_BAUD_ALT : CONSOLE_BAUD;
                xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
                put_frame('E', (const uint8_t *)(next == 4000000u ? "console -> 4000000 Bd" : "console -> 2000000 Bd"),
                          21u);
                vTaskDelay(pdMS_TO_TICKS(150));
                console_baud(next);
                consoleBaud = next;
                xSemaphoreGiveRecursive(printLock);
            }
            else if (key == 'l') { calibrate ^= 1u; log_msg(calibrate ? "zone calibration ON (any loud sound)" : "zone calibration OFF (cough only)"); }
            else if (key == 'z') {
                zoneLayout = (uint8_t)((zoneLayout + 1u) % ZONE_LAYOUTS);
                log_msg("zone layout %ux%u", zone_layouts[zoneLayout][0], zone_layouts[zoneLayout][1]);
            }
        }
        if (HDMI_ENABLE && hardware_has_display()) update_hdmi();
        uint32_t now = ms();
        if (now - lastStatus >= (textMode ? STATUS_MS : 1000u)) {
            lastStatus = now;
            if (textMode) print_text_status(); else send_status();
        }
        int rawActive = ddrOk && rawStream && cameraOn;
        if (!textMode && !rawActive && now - lastFrame >= VIEW_FRAME_MS) {
            lastFrame = now;
            put_frame('V', vision_grid(), GRID_W * GRID_H);
        }
        /* v4: raw camera frame to the viewer in 'Y' chunks: 3-byte offset (LE) + up to 4 KB */
        if (!textMode && snapFull) {
            unsigned n = CAM_SNAP_BYTES - rawPos;
            if (n > CAM_RAW_CHUNK) n = CAM_RAW_CHUNK;
            uint8_t head[3] = {(uint8_t)rawPos, (uint8_t)(rawPos >> 8), (uint8_t)(rawPos >> 16)};
            put_frame2('Y', head, sizeof head, camSnap + rawPos, n);
            rawPos += n;
            if (rawPos >= CAM_SNAP_BYTES) { rawPos = 0; snapFull = 0; }
        }
    }
}

/* ================================================================== vLogTask (1) */
static void log_task(void *unused)
{
    (void)unused;
    uint32_t lastStats = ms();
    for (;;) {
        LogMsg m;
        ++alive[W_LOG];
        if (xQueueReceive(logQ, &m, pdMS_TO_TICKS(500)) == pdPASS) {
            if (textMode) print_line(m.text);
            else put_frame('E', (const uint8_t *)m.text, (unsigned)strlen(m.text));
        }
        if (!textMode || ms() - lastStats < STATS_MS) continue;
        lastStats = ms();
        uint32_t total = 0;
        UBaseType_t n = uxTaskGetSystemState(statusTable, 16, &total);
        total /= 100u;
        xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
        print_line("---- run-time stats: task base/current prio cpu% stack_free_words ----");
        for (UBaseType_t i = 0; i < n; ++i) {
            const TaskStatus_t *t = &statusTable[i];
            unsigned pct = total ? (unsigned)(t->ulRunTimeCounter / total) : 0u;
            xil_printf("  %s p%u/%u %u%% free=%u\r\n", t->pcTaskName, (unsigned)t->uxBasePriority,
                       (unsigned)t->uxCurrentPriority, pct, (unsigned)t->usStackHighWaterMark);
        }
        xil_printf("  heap free=%u min=%u\r\n", (unsigned)xPortGetFreeHeapSize(),
                   (unsigned)xPortGetMinimumEverFreeHeapSize());
        xSemaphoreGiveRecursive(printLock);
    }
}

/* ================================================================== vRecordTask (1) */
/* Resumed by the alarm task on a new fire alarm (event only) or by the 'r' key (ASCII
 * snapshot in text mode). No SD card: the record is the event log on the console. */
static void record_task(void *unused)
{
    (void)unused;
    for (;;) {
        vTaskSuspend(NULL);
        GasState gas = {0};
        xQueuePeek(gasMail, &gas, 0);
        log_msg("RECORD alerts=0x%02x mq5=%u remote=0x%02x", currentAlerts, gas.raw, safety.remote);
        if (!dumpRequested || !textMode) { dumpRequested = 0; continue; }
        dumpRequested = 0;
        static const char ramp[] = " .:-=+*#%@";
        char row[44];
        const uint8_t *g = vision_grid();
        xSemaphoreTakeRecursive(printLock, portMAX_DELAY);
        print_line("---- camera snapshot (80x60 -> 40x15) ----");
        for (unsigned y = 0; y < GRID_H; y += 4) {
            for (unsigned x = 0; x < GRID_W; x += 2) row[x / 2] = ramp[g[y * GRID_W + x] * 9 / 253];
            row[40] = '\r'; row[41] = '\n'; row[42] = 0;
            xil_printf("%s", row);
        }
        xSemaphoreGiveRecursive(printLock);
    }
}

/* ------------------------------------------------------------------ hooks */
void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
    (void)t;
    xil_printf("STACK OVERFLOW in %s\r\n", name);
    for (;;) {}
}
void vApplicationAssert(const char *file, uint32_t line)
{
    xil_printf("configASSERT %s:%u\r\n", file, (unsigned)line);
    for (;;) {}
}
void vApplicationMallocFailedHook(void)
{
    xil_printf("FreeRTOS heap exhausted\r\n");
    for (;;) {}
}

static void require(int ok, const char *what)
{
    if (!ok) { xil_printf("FreeRTOS create failed: %s\r\n", what); for (;;) {} }
}

extern volatile uint32_t g_testOff;      /* hardware.c, written by xsdb (run_test.tcl) */

int main(void)
{
    console_baud(CONSOLE_BAUD);                                    /* v4.3: viewer at 4 Mbaud ('u': 2 M) */
    /* B3: low OCM ends at 0x2FFFF and 0x30000+ is (uninitialised) DDR inside the same 1 MB
     * cacheable MMU section - a prefetch past the top of the stacks would hang the bus. */
    if (g_testOff & 0x100u) Xil_L2CacheDisable();                  /* L2 cache + its prefetch off */
    if (g_testOff & 0x200u) {                                      /* ACTLR bit2: L1 D-side prefetch off */
        uint32_t actlr;
        __asm__ volatile ("mrc p15, 0, %0, c1, c0, 1" : "=r"(actlr));
        actlr &= ~4u;
        __asm__ volatile ("mcr p15, 0, %0, c1, c0, 1\n isb" :: "r"(actlr));
    }
    if (g_testOff & 0x400u)                                        /* B4: DDR sections -> fault (no speculation) */
        for (uint32_t addr = 0x00100000u; addr < 0x40000000u; addr += 0x00100000u)
            Xil_SetTlbAttributes((INTPTR)addr, RESERVED);
    xil_printf("\r\n==== pig-barn guard v3 (Zybo, FreeRTOS, OCM only) variant %d ====\r\n", DONSA_VARIANT);
    xil_printf("g_testOff = 0x%x\r\n", (unsigned)g_testOff);
    /* v4: is the DDR running? run_ddr.tcl initialises it (16-bit, 512 MB), run.tcl does not.
     * DDRC mode status 0xF8006054 low bits = 1: normal operation. */
    ddrOk = !(g_testOff & 0x400u) && (Xil_In32(0xF8006054u) & 7u) == 1u;
    if (ddrOk) {
        extern uint8_t __ddr_bss_start[], __ddr_bss_end[];
        memset(__ddr_bss_start, 0, (size_t)(__ddr_bss_end - __ddr_bss_start));
        for (uint32_t addr = 0x20000000u; addr < 0x40000000u; addr += 0x00100000u)
            Xil_SetTlbAttributes((INTPTR)addr, RESERVED);          /* beyond the 512 MB of the 16-bit DDR */
    }
    if (!ddrOk) {
        /* v4 keeps image buffers in the DDR: without it nothing can run safely */
        xil_printf("v4 needs the DDR: start it with run_ddr.cmd (g_testOff without 0x400).\r\n"
                   "For the OCM-only build use run.cmd with fw\\donsa_v3.elf.\r\n");
        for (;;) {}
    }
    xil_printf("DDR on (16-bit): camera full frames, raw frames to the viewer\r\n");
    emergency[0] = xMessageBufferCreate(4 * (sizeof(Incoming) + 4));
    emergency[1] = xMessageBufferCreate(4 * (sizeof(Incoming) + 4));
    levelStream = xStreamBufferCreate(16 * sizeof(LevelRecord), sizeof(LevelRecord));
    ordinary = xQueueCreate(8, sizeof(Incoming));
    txUrgent = xQueueCreate(6, sizeof(Incoming));
    txNormal = xQueueCreate(6, sizeof(Incoming));
    logQ = xQueueCreate(8, sizeof(LogMsg));
    coughQ = xQueueCreate(4, sizeof(CoughEvent));
    fusionQ = xQueueCreate(4, sizeof(FusionMsg));
    mq5Q = xQueueCreate(4, sizeof(DsPacket));
    gasMail = xQueueCreate(1, sizeof(GasState));
    smokeMail = xQueueCreate(1, sizeof(uint8_t));
    sceneMail = xQueueCreate(1, sizeof(Scene));
    alertMail = xQueueCreate(1, sizeof(uint8_t));
    fusionSet = xQueueCreateSet(4 + 4 + 1);
    cnnSlots = xSemaphoreCreateCounting(CNN_SLOTS, CNN_SLOTS);
    windowReady = xSemaphoreCreateBinary();
    printLock = xSemaphoreCreateRecursiveMutex();
    bigLock = xSemaphoreCreateMutex();
    cardLock = xSemaphoreCreateMutex();                       /* v5 */
    sys = xEventGroupCreate();
    recheckTimer = xTimerCreate("recheck", pdMS_TO_TICKS(RECHECK_MS), pdTRUE, NULL, recheck_cb);
    reminderTimer = xTimerCreate("remind", pdMS_TO_TICKS(REMINDER_MS), pdTRUE, NULL, reminder_cb);
    require(emergency[0] && emergency[1] && levelStream && ordinary && txUrgent && txNormal && logQ &&
            coughQ && fusionQ && mq5Q && gasMail && smokeMail && sceneMail && alertMail && fusionSet && cnnSlots &&
            windowReady && printLock && bigLock && cardLock && sys && recheckTimer && reminderTimer, "objects");
    require(xQueueAddToSet(coughQ, fusionSet) == pdPASS && xQueueAddToSet(fusionQ, fusionSet) == pdPASS &&
            xQueueAddToSet(sceneMail, fusionSet) == pdPASS, "queue set");
    xEventGroupSetBits(sys, SYS_POWER_OK);

    /* stack depths in words: -fstack-usage worst path x2-3 + 50 words FPU context;
     * the log task prints the measured high-water marks every STATS_MS */
    require(xTaskCreate(alarm_task, "alarm", 256, NULL, PRIO_ALARM, &hAlarm) == pdPASS, "alarm");
    require(xTaskCreate(event_task, "event", 256, NULL, PRIO_EVENT, &hEvent) == pdPASS, "event");
    require(xTaskCreate(comm_tx_task, "commtx", 256, NULL, 6, &hTx) == pdPASS, "commtx");
    require(xTaskCreate(watchdog_task, "watchdog", 192, NULL, 6, NULL) == pdPASS, "watchdog");
    require(xTaskCreate(audio_task, "audio", 256, NULL, 5, &hAudio) == pdPASS, "audio");
    require(xTaskCreate(video_task, "video", 640, NULL, 5, &hVideo) == pdPASS, "video");   /* v5: 320 -> 640, label_find() */
    require(xTaskCreate(sensor_task, "sensor", 256, NULL, 5, NULL) == pdPASS, "sensor");
    require(xTaskCreate(cough_task, "cnn", 384, NULL, PRIO_CNN, NULL) == pdPASS, "cnn");
    require(xTaskCreate(fusion_task, "fusion", 256, NULL, 4, NULL) == pdPASS, "fusion");
    require(xTaskCreate(comm_rx_task, "commrx", 256, NULL, 3, NULL) == pdPASS, "commrx");
    require(xTaskCreate(display_task, "display", 320, NULL, 2, NULL) == pdPASS, "display");
    require(xTaskCreate(log_task, "log", 320, NULL, 1, NULL) == pdPASS, "log");
    require(xTaskCreate(record_task, "record", 256, NULL, 1, &hRecord) == pdPASS, "record");
    xTimerStart(recheckTimer, 0);
    xil_printf("free heap before scheduler: %u bytes\r\n", (unsigned)xPortGetFreeHeapSize());
    vTaskStartScheduler();
    xil_printf("scheduler returned\r\n");
    for (;;) {}
}
