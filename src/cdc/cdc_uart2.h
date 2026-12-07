/*
 * Second target UART (UART0) <-> CDC bridge, see cdc_uart2.c
 */

#ifndef CDC_UART2_H
#define CDC_UART2_H

#include <stdint.h>
#include <stdbool.h>
#include "tusb.h"

#if OPT_TARGET_UART2
    void cdc_uart2_init(uint32_t task_prio);

    void cdc_uart2_line_state_cb(bool dtr, bool rts);
    void cdc_uart2_line_coding_cb(cdc_line_coding_t const* line_coding);
    void cdc_uart2_tx_complete_cb(void);
    void cdc_uart2_rx_cb(void);
#endif

#endif
