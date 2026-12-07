/*
 * The MIT License (MIT)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

/**
 * Second target UART (PROBE_UART2_INTERFACE) <-> CDC bridge.
 *
 * This is a variant of cdc_uart.c without RTT and without LED handling.
 *
 * Target -> Probe -> Host
 * -----------------------
 * * UART RX interrupt on_uart2_rx() drains the UART FIFO into \a stream_uart2
 * * cdc_thread() moves data from \a stream_uart2 into the CDC
 *
 * Host -> Probe -> Target
 * -----------------------
 * * cdc_thread() reads from the CDC and writes into the UART TX FIFO
 *   (waits shortly if the FIFO is full, so the CDC applies back pressure to the host)
 *
 * Line coding (baud rate, data bits, parity, stop bits) follows the host's SET_LINE_CODING.
 */

#include <stdio.h>
#include <pico/stdlib.h>
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "task.h"
#include "event_groups.h"

#include "tusb.h"

#include "picoprobe_config.h"
#include "cdc/cdc_uart2.h"


// 8 KiB: at 2 Mbaud (200 kB/s) this covers about 40ms of USB stall
#define STREAM_UART2_SIZE     8192
#define STREAM_UART2_TRIGGER  32

// must preempt the USB interrupt (default 0x80) because the RX FIFO has only 32 entries (160us at 2 Mbaud)
#define UART2_IRQ_PRIORITY    0x40

static TaskHandle_t           task_uart2 = NULL;
static StreamBufferHandle_t   stream_uart2;

static volatile bool m_connected = false;


#define EV_TX_COMPLETE        0x01
#define EV_STREAM             0x02
#define EV_RX                 0x04

static EventGroupHandle_t     events;



static void cdc_thread(void *ptr)
{
    static uint8_t cdc_tx_buf[CFG_TUD_CDC_TX_BUFSIZE];

    for (;;) {
        uint32_t cdc_rx_chars;

        if ( !m_connected) {
            // wait here until connected (and until my terminal program is ready)
            while ( !m_connected) {
                xEventGroupWaitBits(events, EV_TX_COMPLETE | EV_STREAM | EV_RX, pdTRUE, pdFALSE, pdMS_TO_TICKS(1000));
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        cdc_rx_chars = tud_cdc_n_available(CDC_UART2_N);
        if (cdc_rx_chars == 0  &&  xStreamBufferIsEmpty(stream_uart2)) {
            // -> nothing left to do: sleep for a long time
            tud_cdc_n_write_flush(CDC_UART2_N);
            xEventGroupWaitBits(events, EV_TX_COMPLETE | EV_STREAM | EV_RX, pdTRUE, pdFALSE, pdMS_TO_TICKS(10000));
        }
        else if (cdc_rx_chars != 0) {
            // characters host -> probe -> target are handled below
        }
        else {
            // wait until transmission via USB has finished
            xEventGroupWaitBits(events, EV_TX_COMPLETE | EV_STREAM | EV_RX, pdTRUE, pdFALSE, pdMS_TO_TICKS(100));
        }

        //
        // probe -> host
        //
        if ( !xStreamBufferIsEmpty(stream_uart2)) {
            size_t cnt;
            size_t max_cnt;

            max_cnt = tud_cdc_n_write_available(CDC_UART2_N);
            if (max_cnt != 0) {
                max_cnt = MIN(sizeof(cdc_tx_buf), max_cnt);
                cnt = xStreamBufferReceive(stream_uart2, cdc_tx_buf, max_cnt, pdMS_TO_TICKS(500));
                if (cnt != 0) {
                    tud_cdc_n_write(CDC_UART2_N, cdc_tx_buf, cnt);
                }
            }
        }
        else {
            tud_cdc_n_write_flush(CDC_UART2_N);
        }

        //
        // host -> probe -> target
        //
        cdc_rx_chars = tud_cdc_n_available(CDC_UART2_N);
        if (cdc_rx_chars != 0) {
            if ( !uart_is_writable(PROBE_UART2_INTERFACE)) {
                // UART TX FIFO is full: wait a moment, data stays in the CDC buffer
                xEventGroupWaitBits(events, EV_TX_COMPLETE | EV_STREAM | EV_RX, pdTRUE, pdFALSE, pdMS_TO_TICKS(1));
            }
            else {
                // write as many bytes as the UART accepts without blocking
                uint8_t ch;

                while (uart_is_writable(PROBE_UART2_INTERFACE)  &&  tud_cdc_n_read(CDC_UART2_N, &ch, sizeof(ch)) != 0) {
                    uart_get_hw(PROBE_UART2_INTERFACE)->dr = ch;
                }
            }
        }
    }
}   // cdc_thread



void cdc_uart2_line_coding_cb(cdc_line_coding_t const* line_coding)
/**
 * CDC line coding updates are reflected on \a PROBE_UART2_INTERFACE
 */
{
    uint data_bits = line_coding->data_bits;
    uint stop_bits = (line_coding->stop_bits == 2) ? 2 : 1;      // 0: 1 bit, 1: 1.5 bits (not supported by UART), 2: 2 bits
    uart_parity_t parity;

    switch (line_coding->parity) {
        case 1:  parity = UART_PARITY_ODD;   break;
        case 2:  parity = UART_PARITY_EVEN;  break;
        default: parity = UART_PARITY_NONE;  break;              // 0: none, 3/4 (mark/space) are not supported by UART
    }
    if (data_bits < 5  ||  data_bits > 8) {
        data_bits = 8;
    }

    uart_set_baudrate(PROBE_UART2_INTERFACE, line_coding->bit_rate);
    uart_set_format(PROBE_UART2_INTERFACE, data_bits, stop_bits, parity);
}   // cdc_uart2_line_coding_cb



void cdc_uart2_line_state_cb(bool dtr, bool rts)
/**
 * Flush tinyusb buffers on connect/disconnect.
 */
{
    tud_cdc_n_write_clear(CDC_UART2_N);
    tud_cdc_n_read_flush(CDC_UART2_N);
    m_connected = (dtr  ||  rts);
    xEventGroupSetBits(events, EV_TX_COMPLETE);
}   // cdc_uart2_line_state_cb



void cdc_uart2_tx_complete_cb(void)
{
    xEventGroupSetBits(events, EV_TX_COMPLETE);
}   // cdc_uart2_tx_complete_cb



void cdc_uart2_rx_cb(void)
{
    xEventGroupSetBits(events, EV_RX);
}   // cdc_uart2_rx_cb



static void on_uart2_rx(void)
/**
 * UART RX interrupt.  Drains the whole FIFO (max. 32 bytes) into the stream.
 * If not connected, old content is dropped to make room (stream acts as FIFO).
 * If connected and the stream is full, new characters are dropped.
 */
{
    uint8_t buf[32];
    uint32_t cnt = 0;

    while (uart_is_readable(PROBE_UART2_INTERFACE)  &&  cnt < sizeof(buf)) {
        buf[cnt++] = (uint8_t)uart_get_hw(PROBE_UART2_INTERFACE)->dr;
    }

    if (cnt != 0) {
        if ( !m_connected) {
            uint8_t dummy[32];
            size_t available = xStreamBufferSpacesAvailable(stream_uart2);

            while (available < cnt) {
                size_t n = xStreamBufferReceiveFromISR(stream_uart2, dummy, sizeof(dummy), NULL);
                if (n == 0) {
                    break;
                }
                available += n;
            }
        }
        xStreamBufferSendFromISR(stream_uart2, buf, cnt, NULL);
    }

    {
        BaseType_t task_woken = pdFALSE;
        if (xEventGroupSetBitsFromISR(events, EV_STREAM, &task_woken) != pdFAIL) {
            portYIELD_FROM_ISR(task_woken);
        }
    }
}   // on_uart2_rx



void cdc_uart2_init(uint32_t task_prio)
{
    events = xEventGroupCreate();

    stream_uart2 = xStreamBufferCreate(STREAM_UART2_SIZE, STREAM_UART2_TRIGGER);
    if (stream_uart2 == NULL) {
        picoprobe_error("cdc_uart2_init: cannot create stream_uart2\n");
    }

    gpio_set_function(PROBE_UART2_TX, GPIO_FUNC_UART);
    gpio_set_function(PROBE_UART2_RX, GPIO_FUNC_UART);
    gpio_set_pulls(PROBE_UART2_TX, 1, 0);
    gpio_set_pulls(PROBE_UART2_RX, 1, 0);

    uart_init(PROBE_UART2_INTERFACE, PROBE_UART2_BAUDRATE);
    uart_set_format(PROBE_UART2_INTERFACE, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(PROBE_UART2_INTERFACE, true);

    int UART_IRQ = (PROBE_UART2_INTERFACE == uart0) ? UART0_IRQ : UART1_IRQ;
    irq_set_exclusive_handler(UART_IRQ, on_uart2_rx);
    irq_set_priority(UART_IRQ, UART2_IRQ_PRIORITY);
    irq_set_enabled(UART_IRQ, true);
    // RX interrupt fires at 1/8 FIFO fill (4 bytes) or on 32 bit times without new data (RX timeout)
    uart_set_irq_enables(PROBE_UART2_INTERFACE, true, false);

    xTaskCreate(cdc_thread, "CDC-Uart2", configMINIMAL_STACK_SIZE, NULL, task_prio, &task_uart2);
    cdc_uart2_line_state_cb(false, false);
}   // cdc_uart2_init
