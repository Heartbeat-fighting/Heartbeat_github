#include "nrf24l01_receiver.h"

bool NRF24L01_Receiver_Init(SPI_HandleTypeDef *spi)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    if (!NRF_Init(spi, GPIOB, GPIO_PIN_0, NRF_RX)) return false;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return true;
}

RxResult NRF24L01_Receiver_Read(NRF_DataPacket *packet)
{
    // RX_DR 是到达事件。清掉它以后 FIFO 中仍可能有未读的包。
    uint8_t fifo;
    if (!NRF_ReadReg(NRF_FIFO_STATUS, &fifo)) return RX_SPI_ERROR;
    // 纯接收模式未装载 ACK 数据，TX FIFO 必须为空。全 0 或全 1 通常是总线异常。
    if (!(fifo & NRF_TX_EMPTY) || (fifo & NRF_FIFO_RESERVED)) return RX_SPI_ERROR;
    if (fifo & NRF_RX_EMPTY) return RX_EMPTY;

    if (!NRF_Transfer(NRF_READ_PAYLOAD, NULL, packet, sizeof *packet)
        || !NRF_WriteReg(NRF_STATUS, NRF_RX_DR)) return RX_SPI_ERROR;
    return RX_PACKET;
}
