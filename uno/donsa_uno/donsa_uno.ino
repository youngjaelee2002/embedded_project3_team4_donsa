/*
 * 돈사 지킴이 - Arduino Uno (field alarm panel), Arduino_FreeRTOS.
 *   3 commTask   power-fail divider (A0) + water level (A1) + MQ-5 (A2) every 30 ms (was powerTask),
 *                Zybo frames: ALARM (auto ACK), HEARTBEAT -> restart watchdog timer.
 *                Events while the link is down are kept in a queue and sent on recovery.
 *   2 panelTask  button (INT0 -> semaphore): short = ack, long (>= 0.8 s) = ventilate,
 *                RG LED pattern + 3 s fire siren (was alarmTask: merged to save ~130 B of heap)
 * Hooks: malloc failure / stack overflow / task create failure -> red LED blink code 1 / 2 / 3.
 * 2026-12-15: the 16x2 LCD was removed from the build (student); its text is shown by the PC viewer.
 *   watchdog     one-shot software timer, expires = no heartbeat = "MAIN BOARD DOWN"
 *
 * Wiring (checked with the wiring test): LED R = D6, G = D8
 * (yellow = R + G), buzzer D5 (tone), button D2 to GND, power divider A0, water A1,
 * MQ-5 AO A2 (sampled every 250 ms and sent raw to the Zybo as DS_MQ5),
 * D0/D1 = Zybo UART-B through the level shifter (unplug D0/D1 while uploading).
 */
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>
#include <timers.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include "src/donsa.h"
#include "src/reliable.h"

constexpr bool RGB_COMMON_ANODE = false;
constexpr uint8_t RED_PIN = 6, GREEN_PIN = 8, BUZZER_PIN = 5, BUTTON_PIN = 2;
constexpr unsigned int BUZZER_HZ = 2000;
constexpr uint8_t POWER_PIN = A0, WATER_PIN = A1, MQ5_PIN = A2;   // MQ-5 AO -> A2 (VCC 5V, GND)
constexpr unsigned long MQ5_PERIOD_MS = 250UL;                // raw sample to the Zybo (judged there)
constexpr unsigned POWER_OFF = 120, POWER_ON = 180;          // ADC counts, measure on site
constexpr unsigned WATER_LOW = 400, WATER_OK = 460;   // 2026-12-15 student: 400 (was 300/360, same 60 gap)
constexpr unsigned long WATER_LOW_MS = 30000UL;               // low for 30 s = alarm
constexpr unsigned long LINK_TIMEOUT_MS = 2000UL;             // Zybo heartbeat every 0.5 s
constexpr unsigned long LONG_PRESS_MS = 800UL;

static QueueHandle_t pending;          // frames to send (ACKs to the front)
static QueueHandle_t history;          // POWER / WATER events, kept while the link is down
static SemaphoreHandle_t buttonEvent;
static TimerHandle_t linkTimer;
static volatile uint8_t linkLost = 1, powerLost, waterAlarm, alerts, confirmed;
static volatile uint8_t alarmSeq, alarmSeen, ventSent;
static volatile uint16_t powerRaw, waterRaw, mq5Raw;
static uint8_t seq;

static void setColor(bool red, bool green) {
  digitalWrite(RED_PIN, (red != RGB_COMMON_ANODE) ? HIGH : LOW);
  digitalWrite(GREEN_PIN, (green != RGB_COMMON_ANODE) ? HIGH : LOW);
}
static TickType_t ms(uint16_t value) { return pdMS_TO_TICKS(value) + 1; }   // tick = 15 ms

static void linkExpired(TimerHandle_t) { linkLost = 1; }
static void buttonIsr() { xSemaphoreGiveFromISR(buttonEvent, nullptr); }

static void sendPacket(const DsPacket &p) {
  uint8_t bytes[DS_FRAME];
  size_t size = ds_encode(&p, bytes);
  if (size) Serial.write(bytes, size);
}
static void remember(const DsPacket &p) {           // drop the oldest event when full
  if (uxQueueSpacesAvailable(history) == 0) { DsPacket old; xQueueReceive(history, &old, 0); }
  xQueueSend(history, &p, 0);
}

// ---------------------------------------------------------------- power / water / MQ-5 (commTask)
// Was powerTask: merged into commTask to save ~150 B of heap (TCB 48 B + stack). Runs every 30 ms.
static void powerStep() {
  static uint8_t waterLow = 0, lastAlarm = 0, mq5Seq = 0;
  static unsigned long lowSince = 0, lastReport = 0, lastWater = 0, lastMq5 = 0, lastRun = 0, lastLevel = 0;
  {
    const unsigned long now = millis();
    if (now - lastRun < 30UL) return;
    lastRun = now;
    const unsigned power = analogRead(POWER_PIN);
    powerRaw = power;
    const uint8_t lost = powerLost ? power < POWER_ON : power < POWER_OFF;
    if (lost != powerLost || (!linkLost && now - lastReport >= 2000UL)) {   // offline: changes only
      powerLost = lost;
      DsPacket p = {DS_POWER, ++seq, 1, {lost}};
      remember(p);
      lastReport = now;
    }
    if (now - lastWater >= 100UL) {
      lastWater = now;
      const unsigned water = analogRead(WATER_PIN);
      waterRaw = water;
      const uint8_t low = waterLow ? water < WATER_OK : water < WATER_LOW;
      if (low && !waterLow) lowSince = now;
      waterLow = low;
      waterAlarm = low && now - lowSince >= WATER_LOW_MS;
      // 2026-12-15: DS_WATER also carries the A1 level (len 3: alarm, level LE) for the PC viewer;
      // the Zybo reads data[0] as before
      if (waterAlarm != lastAlarm) {
        lastAlarm = waterAlarm;
        DsPacket p = {DS_WATER, 0, 3, {waterAlarm, uint8_t(water), uint8_t(water >> 8)}};
        remember(p);
      } else if (!linkLost && now - lastLevel >= 500UL) {   // level every 0.5 s, plain frame, not stored
        lastLevel = now;
        DsPacket p = {DS_WATER, 0, 3, {waterAlarm, uint8_t(water), uint8_t(water >> 8)}};
        xQueueSend(pending, &p, 0);
      }
    }
    if (now - lastMq5 >= MQ5_PERIOD_MS) {            // MQ-5: plain frame, Zybo applies 484/427 + 1.5 s TTL
      lastMq5 = now;
      const unsigned raw = analogRead(MQ5_PIN);
      mq5Raw = raw;
      DsPacket p = {DS_MQ5, ++mq5Seq, 2, {uint8_t(raw), uint8_t(raw >> 8)}};
      if (!linkLost) xQueueSend(pending, &p, 0);       // stale gas values are not stored
    }
  }
}

// ---------------------------------------------------------------- commTask (3)
static void commTask(void *) {
  DsParser parser = {};
  DsPending eventTx = {};
  DsPacket p;
  for (;;) {
    while (Serial.available() > 0) {
      if (ds_rx(&parser, uint8_t(Serial.read()), &p) != 1) continue;
      if (p.type == DS_HEARTBEAT) {
        xTimerReset(linkTimer, 0);                  // restart the watchdog
        linkLost = 0;
      } else if (p.type == DS_ALARM && p.len == 1) {
        if (!alarmSeen || p.data[0] != alerts) confirmed = 0;   // new alarm bits: sound again
        alerts = p.data[0]; alarmSeq = p.seq; alarmSeen = 1;
        DsPacket ack = {DS_ACK, p.seq, 1, {DS_ALARM}};
        sendPacket(ack);
      } else ds_ack(&eventTx, &p);
    }
    while (xQueueReceive(pending, &p, 0) == pdPASS)
      if (!linkLost || p.type == DS_ACK) sendPacket(p);
    if (!linkLost) {                                // recovery: send the stored events one by one
      int due = ds_due(&eventTx, millis(), 200, 3);
      if (due > 0) sendPacket(eventTx.packet);
      if (!eventTx.active && xQueueReceive(history, &p, 0) == pdPASS) {
        if (p.type & DS_URGENT) ds_offer(&eventTx, &p);   // POWER: ACK + retry
        else sendPacket(p);                               // WATER: plain frame
      }
    }
    powerStep();                                    // power / water / MQ-5, own 30 ms pacing
    vTaskDelay(1);
  }
}

// ---------------------------------------------------------------- alarm pattern (panelTask)
// 2026-12-15 (student): the buzzer is silent except for a 3 s siren when a FIRE alarm starts.
// The siren sweeps SIREN_LO_HZ -> SIREN_HI_HZ -> back every SIREN_PERIOD_MS;
// alarmStep runs every <= 45 ms, so the sweep is done in small steps. A short button press stops it.
constexpr unsigned long SIREN_MS = 3000UL, SIREN_PERIOD_MS = 1000UL;
constexpr unsigned long FIRE_LED_MS = 10000UL;    // red blink lasts at least 10 s after a fire starts
constexpr unsigned int SIREN_LO_HZ = 650, SIREN_HI_HZ = 1500;

static void alarmStep(bool &sounding) {
  static bool fireBefore = false;
  static unsigned long sirenFrom = 0;
  static bool siren = false, fireSeen = false;
  {
    const unsigned long now = millis();
    const bool flash = (now / 250) & 1;
    const uint8_t a = alerts;
    const bool fire = a & DS_ALERT_FIRE, suspect = a & DS_ALERT_SUSPECT;
    // 2026-12-15 (student): green = normal, red blink (+3 s siren) = fire, yellow blink = suspicion
    // (disease: 2 coughs in one zone, gas: fire suspect). NO VENT counts as normal (green).
    const bool disease = a & DS_ALERT_COUGH;
    const bool other = a & ~(DS_ALERT_FIRE | DS_ALERT_SUSPECT | DS_ALERT_COUGH | DS_ALERT_VENT);
    bool red, green;
    if (powerLost) {                                       // local alarm, needs no Zybo
      red = true; green = false;
    } else if (linkLost) {                                 // main board down: red/yellow alternate
      red = true; green = flash;
    } else if (fire || (fireSeen && now - sirenFrom < FIRE_LED_MS)) {   // fire: red blink, >= 10 s
      red = flash; green = false;
    } else if (suspect || disease) {                       // suspicion: yellow blink
      red = flash; green = flash;
    } else if (other || waterAlarm) {                      // fan fail, water, immobile: yellow steady
      red = true; green = true;
    } else {
      red = false; green = true;
    }
    setColor(red, green);
    const bool fireNow = fire && !linkLost;
    if (fireNow && !fireBefore) { siren = true; fireSeen = true; sirenFrom = now; }   // new fire: 3 s siren
    fireBefore = fireNow;
    if (siren && (now - sirenFrom >= SIREN_MS || confirmed)) siren = false;
    if (siren) {
      const unsigned long t = (now - sirenFrom) % SIREN_PERIOD_MS, half = SIREN_PERIOD_MS / 2;
      const unsigned long up = t < half ? t : SIREN_PERIOD_MS - t;           // 0 .. half .. 0
      tone(BUZZER_PIN, SIREN_LO_HZ + (unsigned)((unsigned long)(SIREN_HI_HZ - SIREN_LO_HZ) * up / half));
      sounding = true;
    } else if (sounding) {
      sounding = false;
      noTone(BUZZER_PIN);
    }
  }
}

// ---------------------------------------------------------------- panelTask (2)
static void panelTask(void *) {
  bool down = false, sounding = false;
  unsigned long pressAt = 0;
  for (;;) {
    xSemaphoreTake(buttonEvent, ms(45));           // INT0 edge or 45 ms refresh
    alarmStep(sounding);                           // LED / buzzer pattern every pass
    const unsigned long now = millis();
    const bool pressed = digitalRead(BUTTON_PIN) == LOW;
    if (pressed && !down) { vTaskDelay(ms(30)); if (digitalRead(BUTTON_PIN) == LOW) { down = true; pressAt = now; } }
    else if (!pressed && down) {
      down = false;
      if (now - pressAt >= LONG_PRESS_MS) {        // long press: manual ventilation via the Zybo
        DsPacket p = {DS_MANUAL, 0, 1, {1}};
        xQueueSend(pending, &p, 0);
      } else {                                     // short press: acknowledge
        confirmed = 1;
        if (alarmSeen) { DsPacket p = {DS_ACK, alarmSeq, 2, {DS_ALARM, 1}}; xQueueSendToFront(pending, &p, 0); }
      }
    }
  }
}

// Library hooks are weak: show the reason with the red LED instead of only blinking L.
__attribute__((noinline)) static void haltWith(   // noinline: LTO otherwise inlines it into vPortYield* (+90 KB)
    uint8_t code) {
  wdt_disable();                                   // stop the RTOS tick (WDT) so nothing switches away,
  noTone(BUZZER_PIN);
  for (;;) {                                       // red blinks: 1 = RAM, 2 = STACK, 3 = TASK, then 1 s pause
    for (uint8_t i = 0; i < code; ++i) {
      setColor(true, false); _delay_ms(250); setColor(false, false); _delay_ms(250);
    }
    _delay_ms(1000);
  }
}
extern "C" void vApplicationMallocFailedHook(void) { haltWith(1); }
extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *) { haltWith(2); }

void setup() {
  Serial.begin(115200);
  setColor(false, false);
  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pending = xQueueCreate(2, sizeof(DsPacket));
  history = xQueueCreate(1, sizeof(DsPacket));
  buttonEvent = xSemaphoreCreateBinary();
  linkTimer = xTimerCreate("link", pdMS_TO_TICKS(LINK_TIMEOUT_MS), pdFALSE, nullptr, linkExpired);
  if (!pending || !history || !buttonEvent || !linkTimer ||
      xTaskCreate(commTask, "comm", 200, nullptr, 3, nullptr) != pdPASS ||        // stack bytes, AVR
      xTaskCreate(panelTask, "panel", 260, nullptr, 2, nullptr) != pdPASS)         // button + alarmStep (was 260 with the LCD; kept)
    haltWith(3);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonIsr, CHANGE);
  xTimerStart(linkTimer, 0);
}

void loop() {}
