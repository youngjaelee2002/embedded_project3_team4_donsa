#include "donsa.h"
#include <string.h>

uint8_t ds_crc(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    while (length--) {
        crc ^= *data++;
        for (unsigned i = 0; i < 8; ++i)
            crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1);
    }
    return crc;
}

size_t ds_encode(const DsPacket *p, uint8_t out[DS_FRAME])
{
    if (p->len > DS_PAYLOAD) return 0;
    out[0] = DS_SOF;
    out[1] = p->type;
    out[2] = p->seq;
    out[3] = p->len;
    memcpy(out + 4, p->data, p->len);
    out[4 + p->len] = ds_crc(out + 1, 3u + p->len);
    return 5u + p->len;
}

int ds_rx(DsParser *s, uint8_t byte, DsPacket *p)
{
    if (s->pos == 0 && byte != DS_SOF) return 0;
    s->bytes[s->pos++] = byte;
    if (s->pos < 4) return 0;
    const uint8_t len = s->bytes[3];
    if (len > DS_PAYLOAD) {
        s->pos = (uint8_t)(byte == DS_SOF);
        return -1;
    }
    if (s->pos < 5u + len) return 0;
    s->pos = 0;
    if (ds_crc(s->bytes + 1, 3u + len) != byte) {
        s->pos = (uint8_t)(byte == DS_SOF);
        return -1;
    }
    p->type = s->bytes[1];
    p->seq = s->bytes[2];
    p->len = len;
    memcpy(p->data, s->bytes + 4, len);
    return 1;
}

uint8_t ds_fire(const DsSafety *s, uint32_t now, uint32_t ttl)
{
    uint8_t bits = s->local & (DS_GAS | DS_SMOKE);
    if (s->remote_valid && now - s->stamp < ttl)
        bits |= s->remote & (DS_FLAME | DS_HOT);
    if (!bits) return DS_CLEAR;
    return (bits & (bits - 1u)) ? DS_FIRE : DS_SUSPECT;
}

int ds_hysteresis(int active, int value, int on, int off)
{
    return active ? value > off : value >= on;
}
