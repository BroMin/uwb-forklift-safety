#pragma once

#include "listener.h"
#include "schedule.h"
#include "perf.h"

#ifdef USB_ENABLE
void listener_imu_rate(unsigned rate);
void listener_set_cir(bool enabled);
bool listener_get_cir(void);
bool listener_set_cir_window(unsigned before, unsigned after);
uint32_t listener_get_cir_window(void);
void listener_schedule(const schedule_t *s, unsigned count);
bool listener_hold_rx_for_cir(const rx_listener_pckt_t *packet, uint16_t fp_index_q6, perf_sample_t *obs);
#endif
