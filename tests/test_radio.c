#include <assert.h>
#include <string.h>
#include "nrf24l01.h"
#include "nrf24l01_receiver.h"

GPIO_TypeDef port_a, port_b;
static uint32_t ticks;
static uint8_t regs[32][5];
static bool selected, spi_fault, wrong_channel;
static GPIO_TypeDef *csn_port = GPIOA;
static uint8_t tx_status;
static NRF_DataPacket sent, queue[3];
static int pending;

uint32_t HAL_GetTick(void) { return ticks++; }
void HAL_Delay(uint32_t ms) { ticks += ms; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (port == csn_port && pin == (port == GPIOA ? GPIO_PIN_4 : GPIO_PIN_0))
        selected = state == GPIO_PIN_RESET;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t n, uint32_t ms)
{
    (void)uart;
    (void)buf;
    (void)n;
    (void)ms;
    return HAL_OK;
}

// 仅模拟用到的 SPI 事务。每次第一个字节都是 STATUS，和寄存器读值分开。
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *bus, uint8_t *tx,
                                          uint8_t *rx, uint16_t n, uint32_t ms)
{
    (void)bus;
    (void)ms;
    assert(selected);
    if (spi_fault) return HAL_ERROR;
    rx[0] = regs[7][0];
    uint8_t cmd = tx[0];
    if (cmd < 0x20) {
        assert(n == 2 || n == 6);
        memcpy(rx + 1, regs[cmd], n - 1);
        if (cmd == 0x05 && wrong_channel) rx[1] = 41;
        if (cmd == 0x17) rx[1] = pending ? 0x10 : 0x11;
    } else if (cmd == 0x27) {
        regs[7][0] &= ~tx[1];
    } else if (cmd < 0x40) {
        assert(n == 2 || n == 6);
        memcpy(regs[cmd & 0x1F], tx + 1, n - 1);
    } else if (cmd == 0xA0) {
        assert(n == 21);
        memcpy(&sent, tx + 1, sizeof sent);
        regs[7][0] |= tx_status;
    } else if (cmd == 0x61) {
        assert(pending && n == 21);
        memcpy(rx + 1, &queue[3 - pending], sizeof sent);
        --pending;
    } else {
        assert(n == 1 && (cmd == 0xE1 || cmd == 0xE2));
    }
    return HAL_OK;
}

void test_radio(void)
{
    NRF_DataPacket p = {.gesture = GESTURE_PROBE, .az = 1, .seq = 42};
    wrong_channel = true;
    assert(!NRF24L01_Init(NULL));
    wrong_channel = false;
    assert(NRF24L01_Init(NULL));
    assert(regs[0][0] == 0x0E && regs[5][0] == 40 && regs[0x11][0] == 20);
    assert(!memcmp(regs[0x10], regs[0x0A], 5));
    tx_status = 0x20;
    assert(NRF24L01_TxPacket(&p) == TX_ACK && !memcmp(&p, &sent, sizeof p));
    tx_status = 0x10;
    assert(NRF24L01_TxPacket(&p) == TX_NO_ACK);
    tx_status = 0;
    assert(NRF24L01_TxPacket(&p) == TX_TIMEOUT);
    spi_fault = true;
    assert(NRF24L01_TxPacket(&p) == TX_SPI_ERROR && !selected);
    csn_port = GPIOB;
    assert(!NRF24L01_Receiver_Init(NULL));
    spi_fault = false;

    assert(NRF24L01_Receiver_Init(NULL));
    assert(regs[0][0] == 0x0F);
    assert(NRF24L01_Receiver_Read(&p) == RX_EMPTY);
    regs[7][0] = 0x40;
    pending = 3;
    for (int i = 0; i < 3; ++i) {
        queue[i] = sent;
        queue[i].seq += i;
        assert(NRF24L01_Receiver_Read(&p) == RX_PACKET);
        assert(p.seq == 42u + i && regs[7][0] == 0);
    }
    assert(NRF24L01_Receiver_Read(&p) == RX_EMPTY);
    spi_fault = true;
    assert(NRF24L01_Receiver_Read(&p) == RX_SPI_ERROR && !selected);
}
