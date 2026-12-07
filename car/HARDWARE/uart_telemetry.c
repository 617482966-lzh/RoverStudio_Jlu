#include "uart_telemetry.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>
#include <string.h>

/* Stream3 low-bank and stream7 high-bank flags occupy identical bit positions.
 * HT is cleared but never enabled; completion, transfer/direct/FIFO errors are. */
#define UART_DMA_TC      DMA_HISR_TCIF7
#define UART_DMA_ERRORS  (DMA_HISR_TEIF7 | DMA_HISR_DMEIF7 | DMA_HISR_FEIF7)
#define UART_DMA_FLAGS   (UART_DMA_TC | DMA_HISR_HTIF7 | UART_DMA_ERRORS)
#define UART_DMA_CONFIG  ((4UL << 25) | DMA_SxCR_PL_1 | DMA_SxCR_MINC | \
                         DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE)

typedef struct {
    USART_TypeDef *uart;
    DMA_Stream_TypeDef *stream;
    volatile u32 *status;
    volatile u32 *clear;
    IRQn_Type irq;
} UART_DMA_Hardware;

typedef struct {
    u8 data[2][UART_TELEMETRY_MAX_PACKET];
    u16 length[2];
    u8 active, busy, pending, stopping, ready;
} UART_DMA_State;

static const UART_DMA_Hardware uart_dma_hw[UART_TELEMETRY_PORT_COUNT] = {
    {USART1, DMA2_Stream7, &DMA2->HISR, &DMA2->HIFCR, DMA2_Stream7_IRQn},
    {USART3, DMA1_Stream3, &DMA1->LISR, &DMA1->LIFCR, DMA1_Stream3_IRQn},
    {UART5,  DMA1_Stream7, &DMA1->HISR, &DMA1->HIFCR, DMA1_Stream7_IRQn}
};
static UART_DMA_State uart_dma_state[UART_TELEMETRY_PORT_COUNT];
static u8 uart_dma_initialized;

volatile UART_TelemetryCounters UartTelemetryDiagnostics[UART_TELEMETRY_PORT_COUNT];

/* No wait loops: if EN has not yet cleared, a later Submit retries setup. */
static u8 uart_dma_configure(unsigned int port)
{
    const UART_DMA_Hardware *hw = &uart_dma_hw[port];
    hw->stream->CR &= ~DMA_SxCR_EN;
    if (hw->stream->CR & DMA_SxCR_EN) return 0;
    hw->stream->CR = UART_DMA_CONFIG;
    /* FIFO mode, quarter-full threshold. Do not enable FIFO-error interrupts
     * while using direct mode: the target was aborting every UART packet. */
    hw->stream->FCR = DMA_SxFCR_DMDIS | DMA_SxFCR_FEIE;
    hw->stream->PAR = (u32)(uintptr_t)&hw->uart->DR;
    hw->stream->NDTR = 0;
    *hw->clear = UART_DMA_FLAGS;
    hw->uart->CR3 &= ~USART_CR3_DMAT;
    uart_dma_state[port].ready = 1;
    return 1;
}

static void uart_dma_start(unsigned int port, u8 bank)
{
    const UART_DMA_Hardware *hw = &uart_dma_hw[port];
    UART_DMA_State *state = &uart_dma_state[port];
    hw->uart->CR3 &= ~USART_CR3_DMAT;
    *hw->clear = UART_DMA_FLAGS;
    state->active = bank;
    state->busy = 1;
    state->stopping = 0;
    hw->stream->M0AR = (u32)(uintptr_t)state->data[bank];
    hw->stream->NDTR = state->length[bank];
    /* Publish the copied SRAM bytes before DMA can observe its new address. */
    __DMB();
    hw->stream->CR |= DMA_SxCR_EN;
    /* Arm the stream before exposing a peripheral DMA request. */
    hw->uart->CR3 |= USART_CR3_DMAT;
}

/* Called with DMA IRQ masked, either from its ISR or the producer critical
 * section. Never release the active bank while hardware still owns it. */
static void uart_dma_finish(unsigned int port)
{
    UART_DMA_State *state = &uart_dma_state[port];
    if (uart_dma_hw[port].stream->CR & DMA_SxCR_EN) {
        state->stopping = 1;
        return;
    }
    state->busy = 0;
    state->stopping = 0;
    if (state->pending) {
        u8 bank = (u8)(state->active ^ 1U);
        state->pending = 0;
        uart_dma_start(port, bank);
    }
}

void UART_Telemetry_Init(void)
{
    unsigned int port;
    if (uart_dma_initialized) return;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    for (port = 0; port < UART_TELEMETRY_PORT_COUNT; ++port) {
        NVIC_DisableIRQ(uart_dma_hw[port].irq);
        (void)uart_dma_configure(port);
        /* Set priority explicitly: StdPeriph NVIC_Init(DISABLE) omits it. */
        NVIC_SetPriority(uart_dma_hw[port].irq, 6U);
        NVIC_ClearPendingIRQ(uart_dma_hw[port].irq);
        NVIC_EnableIRQ(uart_dma_hw[port].irq);
    }
    uart_dma_initialized = 1;
}

static u8 uart_dma_reject(void)
{
    unsigned int port;
    for (port = 0; port < UART_TELEMETRY_PORT_COUNT; ++port)
        ++UartTelemetryDiagnostics[port].rejected;
    return 0;
}

u8 UART_Telemetry_Submit(const u8 *data, u16 length)
{
    unsigned int port;
    if (!uart_dma_initialized || data == NULL || length == 0 ||
        length > UART_TELEMETRY_MAX_PACKET || __get_IPSR() != 0)
        return uart_dma_reject();
    /* Only bounded SRAM copies (at most 3*512 bytes) and register writes.
     * No serial TXE polling, kernel queue, allocation or blocking is involved. */
    taskENTER_CRITICAL();
    for (port = 0; port < UART_TELEMETRY_PORT_COUNT; ++port) {
        if (!uart_dma_state[port].ready && !uart_dma_configure(port)) {
            taskEXIT_CRITICAL();
            return uart_dma_reject();
        }
    }
    for (port = 0; port < UART_TELEMETRY_PORT_COUNT; ++port) {
        UART_DMA_State *state = &uart_dma_state[port];
        u8 bank;
        if (state->stopping) uart_dma_finish(port);
        bank = state->busy ? (u8)(state->active ^ 1U) : state->active;
        memcpy(state->data[bank], data, length);
        state->length[bank] = length;
        ++UartTelemetryDiagnostics[port].submitted;
        if (state->busy) {
            if (state->pending) ++UartTelemetryDiagnostics[port].overwritten;
            state->pending = 1;
        } else {
            uart_dma_start(port, bank);
        }
    }
    taskEXIT_CRITICAL();
    return 1;
}

static void uart_dma_irq(unsigned int port)
{
    const UART_DMA_Hardware *hw = &uart_dma_hw[port];
    UART_DMA_State *state = &uart_dma_state[port];
    u32 flags = *hw->status & UART_DMA_FLAGS;
    if (flags == 0) return;
    *hw->clear = UART_DMA_FLAGS;
    if (!state->busy || !(flags & (UART_DMA_TC | UART_DMA_ERRORS))) return;
    if (flags & UART_DMA_ERRORS) {
        ++UartTelemetryDiagnostics[port].errors;
        UartTelemetryDiagnostics[port].last_error_flags = flags;
        hw->uart->CR3 &= ~USART_CR3_DMAT;
    } else {
        ++UartTelemetryDiagnostics[port].completed;
    }
    hw->stream->CR &= ~DMA_SxCR_EN;
    uart_dma_finish(port);
}

void DMA2_Stream7_IRQHandler(void) { uart_dma_irq(0); }
void DMA1_Stream3_IRQHandler(void) { uart_dma_irq(1); }
void DMA1_Stream7_IRQHandler(void) { uart_dma_irq(2); }
