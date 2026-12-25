#ifndef GLOVE_NRF24L01_H
#define GLOVE_NRF24L01_H

#include "nrf24.h"

typedef enum { TX_ACK, TX_NO_ACK, TX_TIMEOUT, TX_SPI_ERROR } TxResult;

bool NRF24L01_Init(SPI_HandleTypeDef *spi);
TxResult NRF24L01_TxPacket(const NRF_DataPacket *packet);

#endif
