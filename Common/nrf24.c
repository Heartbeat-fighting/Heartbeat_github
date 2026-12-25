#include "nrf24.h"
#include <stdio.h>
#include <string.h>

static SPI_HandleTypeDef *bus;
static GPIO_TypeDef *port;
static uint16_t pin;
static const uint8_t address[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};

bool NRF_Transfer(uint8_t cmd, const void *out, void *in, size_t len)
{
    uint8_t tx[1 + sizeof(NRF_DataPacket)];
    uint8_t rx[sizeof tx];
    if (len > sizeof tx - 1) return false;

    tx[0] = cmd;
    if (out) memcpy(tx + 1, out, len);
    else memset(tx + 1, NRF_NOP, len);

    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(bus, tx, rx, (uint16_t)(len + 1), 5);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);

    // 命令字节同时读回 STATUS，bit 7 固定为 0。寄存器数据从下一字节开始。
    if (result != HAL_OK || (rx[0] & 0x80)) return false;
    if (in) memcpy(in, rx + 1, len);
    return true;
}

bool NRF_ReadReg(uint8_t reg, uint8_t *value)
{
    return NRF_Transfer(reg, NULL, value, 1);
}

bool NRF_WriteReg(uint8_t reg, uint8_t value)
{
    return NRF_Transfer(NRF_WRITE_REG | reg, &value, NULL, 1);
}

static bool set_address(uint8_t reg)
{
    uint8_t check[sizeof address];
    return NRF_Transfer(NRF_WRITE_REG | reg, address, NULL, sizeof address)
        && NRF_Transfer(reg, NULL, check, sizeof check)
        && memcmp(check, address, sizeof address) == 0;
}

bool NRF_Init(SPI_HandleTypeDef *spi, GPIO_TypeDef *csn_port, uint16_t csn_pin, NRF_Mode mode)
{
    bus = spi;
    port = csn_port;
    pin = csn_pin;
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    HAL_Delay(150);

    // 固定长度、管道 0、自动应答。CE 拉高前写入并核对两端的实际配置。
    const uint8_t config[][2] = {
        {NRF_EN_AA, 1}, {NRF_EN_RXADDR, 1}, {NRF_SETUP_AW, 3},
        {NRF_SETUP_RETR, 0x1A}, {NRF_RF_CH, 40}, {NRF_RF_SETUP, 0x0E},
        {NRF_RX_PW_P0, sizeof(NRF_DataPacket)},
        {NRF_CONFIG, mode == NRF_RX ? 0x0F : 0x0E}
    };
    for (size_t i = 0; i < sizeof config / sizeof config[0]; ++i) {
        uint8_t reg = config[i][0], value = config[i][1], check;
        if (!NRF_WriteReg(reg, value) || !NRF_ReadReg(reg, &check)) return false;
        // RF_SETUP 的最低位在 nRF24L01+ 上已废弃。
        if (reg == NRF_RF_SETUP) check &= 0xFE;
        if (check != value) return false;
    }
    if (!set_address(NRF_RX_ADDR_P0) || !set_address(NRF_TX_ADDR)
        || !NRF_WriteReg(NRF_STATUS, NRF_RX_DR | NRF_TX_DS | NRF_MAX_RT)
        || !NRF_Transfer(NRF_FLUSH_RX, NULL, NULL, 0)
        || !NRF_Transfer(NRF_FLUSH_TX, NULL, NULL, 0)) return false;

    HAL_Delay(2);
    return true;
}

void NRF_DumpRegs(UART_HandleTypeDef *uart)
{
    char buf[96];
    uint8_t cfg, status, ch, rf, fifo;
    if (!NRF_ReadReg(NRF_CONFIG, &cfg) || !NRF_ReadReg(NRF_STATUS, &status)
        || !NRF_ReadReg(NRF_RF_CH, &ch) || !NRF_ReadReg(NRF_RF_SETUP, &rf)
        || !NRF_ReadReg(NRF_FIFO_STATUS, &fifo)) {
        static const char error[] = "NRF SPI error\r\n";
        HAL_UART_Transmit(uart, (uint8_t *)error, sizeof error - 1, 20);
        return;
    }
    int n = snprintf(buf, sizeof buf,
                     "NRF CONFIG=%02X STATUS=%02X CH=%u RF_SETUP=%02X FIFO=%02X\r\n",
                     cfg, status, ch, rf, fifo);
    if (n > 0 && (size_t)n < sizeof buf) HAL_UART_Transmit(uart, (uint8_t *)buf, n, 20);
}
