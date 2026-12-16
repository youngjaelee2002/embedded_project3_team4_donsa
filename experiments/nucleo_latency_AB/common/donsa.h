#ifndef DONSA_H
#define DONSA_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum {
    DS_SOF = 0xa5, DS_URGENT = 0x80, DS_PAYLOAD = 16, DS_FRAME = 21,
    DS_HEARTBEAT = 1, DS_ENV = 2, DS_WATER = 3, DS_MANUAL = 4,
    DS_POWER = 0x85, DS_SAFETY = 0x86, DS_ALARM = 0x87,
    DS_FAN_STOP = 0x88, DS_ACK = 0x89, DS_TEST = 0x8a, DS_MQ5 = 0x8b
};
/* DS_MQ5 payload: 10-bit Uno A2 ADC code, little-endian (same as v2_full_integration_ocm). */
enum { DS_MQ5_MAX = 1023 };
enum { DS_FLAME=1, DS_HOT=2, DS_GAS=4, DS_SMOKE=8, DS_LOCAL_STOP=16, DS_FAN_ON=32 };
enum { DS_CLEAR, DS_SUSPECT, DS_FIRE };
enum {
    DS_ALERT_FIRE=1, DS_ALERT_SUSPECT=2, DS_ALERT_FAN=4, DS_ALERT_VENT=8,
    DS_ALERT_WATER=16, DS_ALERT_IMMOBILE=32, DS_ALERT_COUGH=64, DS_ALERT_POWER=128
};
typedef struct { uint8_t type, seq, len, data[DS_PAYLOAD]; } DsPacket;
typedef struct { uint8_t pos, bytes[DS_FRAME]; } DsParser;
typedef struct {
    uint8_t local, remote, remote_valid;
    uint32_t stamp;
} DsSafety;

uint8_t ds_crc(const uint8_t *data, size_t length);
size_t ds_encode(const DsPacket *packet, uint8_t out[DS_FRAME]);
int ds_rx(DsParser *parser, uint8_t byte, DsPacket *out);
uint8_t ds_fire(const DsSafety *s, uint32_t now, uint32_t ttl);
int ds_hysteresis(int active, int value, int on, int off);
#ifdef __cplusplus
}
#endif
#endif
