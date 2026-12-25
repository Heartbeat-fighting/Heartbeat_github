#ifndef HOST_HAL_H
#define HOST_HAL_H

#include <stdint.h>

// 仅供电脑端测试。两个 Keil 工程不包含本目录。
typedef int GPIO_TypeDef;
typedef int SPI_HandleTypeDef;
typedef int UART_HandleTypeDef;
typedef int I2C_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef port_a, port_b;
#define GPIOA (&port_a)
#define GPIOB (&port_b)
#define GPIO_PIN_0 1
#define GPIO_PIN_4 16
#define GPIO_PIN_8 256
#define I2C_MEMADD_SIZE_8BIT 1

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *, uint16_t, uint16_t, uint16_t,
                                    uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *, uint16_t, uint16_t, uint16_t,
                                     uint8_t *, uint16_t, uint32_t);
#endif
