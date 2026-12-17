#pragma once

#include "listener.h"
#include "schedule.h"
#include "perf.h"

#ifdef USB_ENABLE
/* Software counters accumulate across J20 opens, independently of PERF. */
typedef struct {
    uint32_t listener_loops, report_loops;
    uint32_t sync_try, sync_ok, sync_reject, sync_timeout, sync_late, sync_defer;
    uint32_t imu_requested, imu_init_fail;
} listener_stats_t;

listener_stats_t listener_stats(void);
void listener_signal(unsigned index, rx_listener_pckt_t *p, perf_sample_t *obs);
void listener_imu_rate(unsigned rate);
void listener_set_cir(bool enabled);
bool listener_get_cir(void);
bool listener_set_cir_window(unsigned before, unsigned after);
uint32_t listener_get_cir_window(void);
void listener_schedule(const schedule_t *s, unsigned count);
void listener_sync_sent(const dwt_cb_data_t *event);
bool listener_hold_rx_for_cir(const rx_listener_pckt_t *packet, uint16_t fp_index_q6, perf_sample_t *obs);
#endif
