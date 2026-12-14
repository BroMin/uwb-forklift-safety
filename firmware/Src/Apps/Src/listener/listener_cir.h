#pragma once

#include "listener.h"
#include "tag_period.h"
#include "perf.h"

#ifdef USB_ENABLE
void listener_imu_rate(unsigned rate);
void listener_set_cir(bool enabled);
bool listener_get_cir(void);
bool listener_set_cir_window(unsigned before, unsigned after);
uint32_t listener_get_cir_window(void);
bool listener_set_tag_period(const tag_period_t *period);
bool listener_hold_rx_for_cir(const rx_listener_pckt_t *packet, uint16_t fp_index_q6, perf_sample_t *obs);
#endif
