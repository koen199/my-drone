#include <stdio.h>
#include "main.h"
#include "packet.h"
#include "serial.h"

#define TX_SIZE 8192U          //power of 2
#define SERIAL_IRQ_PRIORITY 5U

//DMA1 cannot access DTCM, where .bss is
static uint8_t tx[TX_SIZE] __attribute__((section(".dma_buffer")));
static volatile uint32_t tx_head;      //total bytes queued
static volatile uint32_t tx_tail;      //total bytes sent
static volatile uint32_t tx_sending;   //bytes in the running DMA transfer

static DMA_HandleTypeDef hdma_tx;
static char stdout_buffer[256];

static void tx_queue(const uint8_t *data, uint32_t len)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(TX_SIZE - (tx_head - tx_tail) >= len){
        for(uint32_t i = 0; i < len; i++){
            tx[tx_head++ % TX_SIZE] = data[i];
        }
    }
    __set_PRIMASK(primask);
}

int serial_init(void)
{
    UART_HandleTypeDef *huart = &hcom_uart[COM1];
    huart->Init.BaudRate = SERIAL_BAUD_RATE;
    if(HAL_UART_Init(huart) != HAL_OK) return -1;

    __HAL_RCC_DMA1_CLK_ENABLE();
    hdma_tx.Instance = DMA1_Stream0;
    hdma_tx.Init.Request = DMA_REQUEST_USART3_TX;
    hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_tx.Init.Mode = DMA_NORMAL;
    hdma_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&hdma_tx) != HAL_OK) return -1;
    __HAL_LINKDMA(huart, hdmatx, hdma_tx);

    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, SERIAL_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(USART3_IRQn, SERIAL_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    //One packet per printed line
    setvbuf(stdout, stdout_buffer, _IOLBF, sizeof(stdout_buffer));

    //Ends a packet that was cut off by a reset
    const uint8_t end = 0;
    tx_queue(&end, 1);
    return 0;
}

void serial_send(uint8_t type, const void *data, uint32_t len)
{
    uint8_t encoded[PACKET_MAX_ENCODED];
    tx_queue(encoded, packet_encode(type, data, len, encoded));
}

void serial_flush(void)
{
    if(tx_sending != 0 || tx_head == tx_tail) return;

    const uint32_t start = tx_tail % TX_SIZE;
    uint32_t n = tx_head - tx_tail;
    if(n > TX_SIZE - start) n = TX_SIZE - start;

    tx_sending = n;
    if(HAL_UART_Transmit_DMA(&hcom_uart[COM1], &tx[start], (uint16_t)n) != HAL_OK){
        tx_sending = 0;
    }
}

void serial_flush_blocking(uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();
    fflush(stdout);
    while(tx_head != tx_tail && HAL_GetTick() - start < timeout_ms){
        serial_flush();
    }
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    for(int i = 0; i < len; i += PACKET_MAX_PAYLOAD){
        const int n = len - i;
        serial_send(SERIAL_TYPE_TEXT, ptr + i, n > PACKET_MAX_PAYLOAD ? PACKET_MAX_PAYLOAD : n);
    }
    return len;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart != &hcom_uart[COM1]) return;
    tx_tail += tx_sending;
    tx_sending = 0;
}

//The failed bytes stay queued and are sent again
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart == &hcom_uart[COM1]) tx_sending = 0;
}

void DMA1_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_tx);
}

void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&hcom_uart[COM1]);
}
