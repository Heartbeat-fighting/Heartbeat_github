#include "nrf24l01.h"

static void set_ce(GPIO_PinState state)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, state);
}

bool NRF24L01_Init(SPI_HandleTypeDef *spi)
{
    set_ce(GPIO_PIN_RESET);
    return NRF_Init(spi, GPIOA, GPIO_PIN_4, NRF_TX);
}

TxResult NRF24L01_TxPacket(const NRF_DataPacket *packet)
{
    // 一次只排一个包。上次超时、没有 ACK 或 SPI 中断时，丢掉遗留的旧指令。
    if (!NRF_Transfer(NRF_FLUSH_TX, NULL, NULL, 0)
        || !NRF_WriteReg(NRF_STATUS, NRF_TX_DS | NRF_MAX_RT)
        || !NRF_Transfer(NRF_WRITE_PAYLOAD, packet, NULL, sizeof *packet)) {
        return TX_SPI_ERROR;
    }

    set_ce(GPIO_PIN_SET);
    HAL_Delay(1);
    set_ce(GPIO_PIN_RESET);

    uint32_t start = HAL_GetTick();
    do {
        uint8_t status;
        if (!NRF_ReadReg(NRF_STATUS, &status) || (status & 0x80)) return TX_SPI_ERROR;
        if (status & NRF_MAX_RT) return TX_NO_ACK;
        if (status & NRF_TX_DS) return TX_ACK;
    } while (HAL_GetTick() - start < 12);
    return TX_TIMEOUT;
}
