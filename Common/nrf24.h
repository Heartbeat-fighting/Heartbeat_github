#ifndef NRF24_H
#define NRF24_H

#include <stdbool.h>
#include "stm32f1xx_hal.h"
#include "control_packet.h"

enum {
    NRF_CONFIG = 0x00, NRF_EN_AA = 0x01, NRF_EN_RXADDR = 0x02,
    NRF_SETUP_AW = 0x03, NRF_SETUP_RETR = 0x04, NRF_RF_CH = 0x05,
    NRF_RF_SETUP = 0x06, NRF_STATUS = 0x07, NRF_RX_ADDR_P0 = 0x0A,
    NRF_TX_ADDR = 0x10, NRF_RX_PW_P0 = 0x11, NRF_FIFO_STATUS = 0x17
};

enum {
    NRF_WRITE_REG = 0x20, NRF_READ_PAYLOAD = 0x61, NRF_WRITE_PAYLOAD = 0xA0,
    NRF_FLUSH_TX = 0xE1, NRF_FLUSH_RX = 0xE2, NRF_NOP = 0xFF
};

enum {
    NRF_RX_DR = 0x40, NRF_TX_DS = 0x20, NRF_MAX_RT = 0x10, NRF_RX_EMPTY = 0x01
};

#define NRF_TX_EMPTY 0x10
#define NRF_FIFO_RESERVED 0x8C

typedef enum { NRF_TX, NRF_RX } NRF_Mode;

// 每块板只有一个模块。CE 由各自的收发代码控制。
bool NRF_Init(SPI_HandleTypeDef *spi, GPIO_TypeDef *csn_port, uint16_t csn_pin, NRF_Mode mode);
bool NRF_ReadReg(uint8_t reg, uint8_t *value);
bool NRF_WriteReg(uint8_t reg, uint8_t value);
bool NRF_Transfer(uint8_t cmd, const void *out, void *in, size_t len);
void NRF_DumpRegs(UART_HandleTypeDef *uart);

#endif
