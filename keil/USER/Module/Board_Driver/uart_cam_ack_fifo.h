#ifndef UART_CAM_ACK_FIFO_H
#define UART_CAM_ACK_FIFO_H

#include <stdbool.h>
#include <stdint.h>

#include "nudec_uart_protocol.h"

#define UART_CAM_ACK_QUEUE_CAPACITY 8U

typedef struct {
    NudecAck entries[UART_CAM_ACK_QUEUE_CAPACITY];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
} UartCamAckFifo;

static inline void UartCamAckFifo_Init(UartCamAckFifo *fifo)
{
    fifo->head = 0U;
    fifo->tail = 0U;
    fifo->count = 0U;
}

static inline bool UartCamAckFifo_Push(UartCamAckFifo *fifo,
                                      const NudecAck *ack)
{
    if (fifo->count >= UART_CAM_ACK_QUEUE_CAPACITY)
    {
        return false;
    }

    fifo->entries[fifo->tail] = *ack;
    fifo->tail = (uint8_t)((fifo->tail + 1U)
                           % UART_CAM_ACK_QUEUE_CAPACITY);
    fifo->count++;
    return true;
}

static inline bool UartCamAckFifo_Pop(UartCamAckFifo *fifo, NudecAck *ack)
{
    if (fifo->count == 0U)
    {
        return false;
    }

    *ack = fifo->entries[fifo->head];
    fifo->head = (uint8_t)((fifo->head + 1U)
                           % UART_CAM_ACK_QUEUE_CAPACITY);
    fifo->count--;
    return true;
}

#endif
