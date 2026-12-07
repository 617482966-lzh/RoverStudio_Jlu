#ifndef UART_TELEMETRY_H
#define UART_TELEMETRY_H

#include "sys.h"

#define UART_TELEMETRY_MAX_PACKET 512U
#define UART_TELEMETRY_PORT_COUNT 3U

/* Port order: USART1, USART3, UART5. Read counters in task context. */
typedef struct {
    u32 submitted, completed, errors, overwritten, rejected;
    u32 last_error_flags;
} UART_TelemetryCounters;

extern volatile UART_TelemetryCounters UartTelemetryDiagnostics[UART_TELEMETRY_PORT_COUNT];

/* Call once after USART initialization and before the scheduler starts.
 * Reserves DMA2 stream7/ch4, DMA1 stream3/ch4 and DMA1 stream7/ch4. */
void UART_Telemetry_Init(void);

/* Single task producer. Copies one complete packet to all three UARTs.
 * Returns one when accepted, zero for invalid arguments/uninitialized DMA.
 * Each UART keeps one active packet plus the most recent pending packet.
 * Do not mix polling writes to these UARTs with active telemetry DMA. */
u8 UART_Telemetry_Submit(const u8 *data, u16 length);

#endif
