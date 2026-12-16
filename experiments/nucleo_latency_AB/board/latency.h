#pragma once
#include <stdint.h>
int app_ready(void);
int app_local_stop(void);
void latency_edge(uint32_t at, int active);
void latency_relay(int on, uint32_t at);
void latency_event(uint32_t at);
void latency_poll(void);
void latency_header(void);
