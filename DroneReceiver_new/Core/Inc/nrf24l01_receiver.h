#ifndef NRF24L01_RECEIVER_H
#define NRF24L01_RECEIVER_H

#include "nrf24.h"

typedef enum { RX_EMPTY, RX_PACKET, RX_SPI_ERROR } RxResult;

bool NRF24L01_Receiver_Init(SPI_HandleTypeDef *spi);
RxResult NRF24L01_Receiver_Read(NRF_DataPacket *packet);

#endif
