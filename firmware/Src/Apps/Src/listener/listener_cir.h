#pragma once

#include "listener.h"

#ifdef USB_ENABLE
void listener_set_cir(bool enabled);
bool listener_get_cir(void);
bool listener_hold_rx_for_cir(const rx_listener_pckt_t *packet, uint16_t fp_index_q6);
#endif
