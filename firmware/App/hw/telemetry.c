/*
 * telemetry.c - see telemetry.h.
 *
 * Ring buffer: the main loop writes at `head`, the UART TX-complete interrupt
 * advances `tail`. The main loop only starts a transfer when none is running, and the
 * interrupt starts the next chunk when one finishes, so each index has one writer.
 */
#include "hw/telemetry.h"

#include <stdbool.h>
#include <stdio.h>

#include "hw/pins.h"

#define TX_BUF_SIZE 1024u /* power of two */

static char s_buf[TX_BUF_SIZE];
static volatile uint32_t s_head;      /* next write position (main loop)      */
static volatile uint32_t s_tail;      /* next byte to send (UART interrupt)    */
static volatile uint32_t s_inflight;  /* bytes handed to HAL_UART_Transmit_IT  */
static volatile bool s_busy;
static uint32_t s_dropped;

/* Start sending the next contiguous chunk. Called with no transfer running. */
static void start_next_chunk(void)
{
    uint32_t head = s_head;
    uint32_t tail = s_tail;
    if (head == tail) {
        s_busy = false;
        return;
    }
    uint32_t start = tail % TX_BUF_SIZE;
    uint32_t len = head - tail;
    if (start + len > TX_BUF_SIZE) {
        len = TX_BUF_SIZE - start; /* up to the end of the buffer; rest next time */
    }
    s_inflight = len;
    s_busy = true;
    if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)&s_buf[start], (uint16_t)len) != HAL_OK) {
        /* UART not ready: drop this chunk rather than wedge the buffer */
        s_tail = tail + len;
        s_inflight = 0;
        s_busy = false;
    }
}

void telemetry_init(void)
{
    s_head = 0;
    s_tail = 0;
    s_inflight = 0;
    s_busy = false;
    s_dropped = 0;
    setvbuf(stdout, NULL, _IONBF, 0);
}

uint32_t telemetry_write(const char *data, uint32_t len)
{
    uint32_t queued = 0;
    for (uint32_t i = 0; i < len; i++) {
        uint32_t head = s_head;
        if ((head - s_tail) >= TX_BUF_SIZE) {
            s_dropped += len - i;
            break;
        }
        s_buf[head % TX_BUF_SIZE] = data[i];
        s_head = head + 1u;
        queued++;
    }
    /* The TX interrupt cannot run in the middle of this check-and-start: if a transfer
     * is running it will pick up the new bytes when it completes. */
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (!s_busy) {
        start_next_chunk();
    }
    __set_PRIMASK(irq);
    return queued;
}

uint32_t telemetry_dropped(void)
{
    return s_dropped;
}

uint32_t telemetry_pending(void)
{
    return s_head - s_tail;
}

int __io_putchar(int ch)
{
    char c = (char)ch;
    if (c == '\n') {
        telemetry_write("\r", 1); /* terminals on the phone/PC expect CRLF */
    }
    telemetry_write(&c, 1);
    return ch;
}

/* HAL weak callback: a chunk finished sending. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }
    s_tail = s_tail + s_inflight;
    s_inflight = 0;
    start_next_chunk();
}

/* HAL weak callback: on a UART error, skip the chunk and keep going. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }
    s_tail = s_tail + s_inflight;
    s_inflight = 0;
    start_next_chunk();
}
