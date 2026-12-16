#ifndef DONSA_RELIABLE_H
#define DONSA_RELIABLE_H
#include "donsa.h"
typedef struct {
    DsPacket packet;
    uint32_t sent;
    uint8_t active, attempts;
} DsPending;

static inline void ds_offer(DsPending *p, const DsPacket *packet)
{
    p->packet = *packet;
    p->active = 1;
    p->attempts = 0;
}

static inline int ds_due(DsPending *p, uint32_t now, uint32_t timeout, uint8_t tries)
{
    if (!p->active || (p->attempts && now - p->sent < timeout)) return 0;
    if (p->attempts >= tries) { p->active = 0; return -1; }
    p->sent = now;
    ++p->attempts;
    return 1;
}

static inline void ds_ack(DsPending *p, const DsPacket *ack)
{
    if (ack->type == DS_ACK && ack->len >= 1 && ack->seq == p->packet.seq &&
        ack->data[0] == p->packet.type) p->active = 0;
}
#endif
