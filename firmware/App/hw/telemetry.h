/*
 * telemetry.h - debug output over the HC-05 Bluetooth module (USART1, 9600 8N1).
 *
 * printf() is redirected here: CubeIDE's syscalls.c calls __io_putchar() for every
 * character, which this module puts into a ring buffer that is sent with interrupt-
 * driven UART transmission. printf therefore never blocks; if the buffer is full,
 * characters are dropped and counted.
 *
 * 9600 baud is about 960 characters per second. Keep output short.
 * Never call printf from the control-loop interrupt.
 *
 * Needs: USART1 global interrupt enabled in CubeMX (NVIC tab).
 * Floats in printf need "Use float with printf" (-u _printf_float) in the CubeIDE
 * linker settings; this code prints scaled integers instead so it is not required.
 */
#ifndef HW_TELEMETRY_H
#define HW_TELEMETRY_H

#include <stdint.h>

/* Make stdout unbuffered and reset the ring buffer. */
void telemetry_init(void);

/* Queue raw bytes for sending. Returns the number of bytes queued. */
uint32_t telemetry_write(const char *data, uint32_t len);

/* Number of characters dropped because the buffer was full. */
uint32_t telemetry_dropped(void);

/* Bytes still waiting to be sent. */
uint32_t telemetry_pending(void);

/* newlib hook used by syscalls.c _write(). */
int __io_putchar(int ch);

#endif /* HW_TELEMETRY_H */
