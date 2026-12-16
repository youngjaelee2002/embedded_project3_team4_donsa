#ifndef DONSA_MQ5_H
#define DONSA_MQ5_H

#include "donsa.h"

/* Provisional 10-bit ADC codes. Calibrate with the installed Uno and module. */
#ifndef DS_MQ5_ON
#define DS_MQ5_ON 250
#endif
#ifndef DS_MQ5_OFF
#define DS_MQ5_OFF 220
#endif
#define DS_MQ5_TTL_MS 1500u

_Static_assert(0 <= DS_MQ5_OFF && DS_MQ5_OFF < DS_MQ5_ON &&
               DS_MQ5_ON <= DS_MQ5_MAX, "Invalid MQ-5 ADC thresholds");

typedef struct {
    uint32_t received_at;
    uint16_t raw;
    uint8_t seen, active;
} Mq5Reading;

static inline int mq5_fresh(const Mq5Reading *reading,uint32_t now)
{
    return reading->seen && now-reading->received_at<DS_MQ5_TTL_MS;
}

static inline void mq5_receive(Mq5Reading *reading,const DsPacket *packet,uint32_t now)
{
    if(packet->type!=DS_MQ5 || packet->len!=2) return;
    unsigned raw=packet->data[0] | ((unsigned)packet->data[1]<<8);
    if(raw>DS_MQ5_MAX) return;

    reading->raw=(uint16_t)raw;
    reading->active=(uint8_t)ds_hysteresis(reading->active,(int)raw,DS_MQ5_ON,DS_MQ5_OFF);
    reading->received_at=now;
    reading->seen=1;
}

#endif
