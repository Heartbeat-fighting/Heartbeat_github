/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 手势手套主程序
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"
#include "mpu6050.h"
#include "gesture.h"
#include "nrf24l01.h"
#include <stdio.h>
#include <string.h>

void SystemClock_Config(void);

static void log_line(const char *text)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 20);
}

#ifndef GLOVE_LINK_TEST
static void start_imu(MPU6050_Data *imu)
{
    for (;;) {
        if (!MPU6050_Init(&hi2c1)) {
            log_line("IMU init failed\r\n");
        } else if (!MPU6050_Calibrate(&hi2c1, imu)) {
            log_line("IMU calibration failed: check I2C and keep glove level\r\n");
        } else {
            log_line("IMU ready\r\n");
            return;
        }
        HAL_Delay(500);
    }
}
#endif

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_USART1_UART_Init();

    while (!NRF24L01_Init(&hspi1)) {
        log_line("TX radio init failed\r\n");
        NRF_DumpRegs(&huart1);
        HAL_Delay(500);
    }
    NRF_DumpRegs(&huart1);

#ifdef GLOVE_LINK_TEST
    log_line("TX probe mode\r\n");
#else
    MX_I2C1_Init();
    MPU6050_Data imu = {0};
    start_imu(&imu);
    uint32_t previous = HAL_GetTick();
#endif

    uint32_t seq = 0, last_log = HAL_GetTick();
    unsigned long ack = 0, no_ack = 0, timeout = 0, spi_errors = 0;
    while (1) {
        NRF_DataPacket packet = {0};
#ifdef GLOVE_LINK_TEST
        packet.gesture = GESTURE_PROBE;
        packet.az = 1.0f;
#else
        if (!MPU6050_ReadAll(&hi2c1, &imu)) {
            // 避免沿用上一次的动作。恢复后重新估计零偏。
            log_line("IMU read failed, TX paused\r\n");
            start_imu(&imu);
            previous = HAL_GetTick();
            continue;
        }
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - previous;
        previous = now;
        if (elapsed == 0 || elapsed > 100) continue;

        MPU6050_CalcAttitude(&imu, elapsed * 0.001f);
        packet.gesture = Gesture_Recognize(&imu);
        packet.roll = imu.roll;
        packet.pitch = imu.pitch;
        packet.az = imu.az;
#endif
        packet.seq = seq++;
        switch (NRF24L01_TxPacket(&packet)) {
            case TX_ACK:       ++ack; break;
            case TX_NO_ACK:    ++no_ack; break;
            case TX_TIMEOUT:   ++timeout; break;
            case TX_SPI_ERROR: ++spi_errors; break;
        }

        if (HAL_GetTick() - last_log >= 1000) {
            char buf[160];
            snprintf(buf, sizeof buf,
                     "TX seq=%lu %s roll=%d pitch=%d az_mg=%d ack=%lu no_ack=%lu timeout=%lu spi=%lu\r\n",
                     (unsigned long)packet.seq, Gesture_GetName((GestureType)packet.gesture),
                     (int)packet.roll, (int)packet.pitch, (int)(1000 * packet.az),
                     ack, no_ack, timeout, spi_errors);
            log_line(buf);
            last_log = HAL_GetTick();
        }
        HAL_Delay(10);
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
