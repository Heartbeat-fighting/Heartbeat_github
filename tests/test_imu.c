#include <assert.h>
#include <math.h>
#include <string.h>
#include "gesture.h"

static bool read_error, write_error;
static uint8_t sample[14];

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg,
                                  uint16_t size, uint8_t *buf, uint16_t len, uint32_t timeout)
{
    (void)bus;
    (void)timeout;
    assert(addr == 0xD0 && size == 1);
    if (read_error) return HAL_ERROR;
    if (reg == 0x75 && len == 1) *buf = 0x68;
    else {
        assert(reg == 0x3B && len == sizeof sample);
        memcpy(buf, sample, len);
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg,
                                   uint16_t size, uint8_t *buf, uint16_t len, uint32_t timeout)
{
    (void)bus;
    (void)timeout;
    (void)reg;
    (void)buf;
    assert(addr == 0xD0 && size == 1 && len == 1);
    return write_error ? HAL_ERROR : HAL_OK;
}

void test_imu(void)
{
    MPU6050_Data d = {0};
    assert(MPU6050_Init(NULL));
    write_error = true;
    assert(!MPU6050_Init(NULL));
    write_error = false;
    read_error = true;
    assert(!MPU6050_Init(NULL));
    assert(!MPU6050_ReadAll(NULL, &d));
    read_error = false;
    assert(!MPU6050_ReadAll(NULL, &d)); // 全 0
    memset(sample, 0xFF, sizeof sample);
    assert(!MPU6050_ReadAll(NULL, &d));
    memset(sample, 0, sizeof sample);

    // 静止样本 Z = 16384，陀螺仪 X = -131。
    sample[4] = 0x40;
    sample[8] = 0xFF;
    sample[9] = 0x7D;
    assert(MPU6050_ReadAll(NULL, &d) && d.gx == -1 && d.az == 1);
    assert(MPU6050_Calibrate(NULL, &d));
    assert(MPU6050_ReadAll(NULL, &d) && d.gx == 0);
    sample[4] = 0x60;
    assert(!MPU6050_Calibrate(NULL, &d));

    d = (MPU6050_Data){.ay = 0.5f, .az = 0.8660254f};
    MPU6050_CalcAttitude(&d, 0.01f);
    assert(fabsf(d.roll - 0.6f) < 0.001f);
    for (int i = 0; i < 500; ++i) MPU6050_CalcAttitude(&d, 0.01f);
    assert(fabsf(d.roll - 30) < 0.01f);
    assert(Gesture_Recognize(&d) == GESTURE_RIGHT);

    d = (MPU6050_Data){.ax = 0.7f, .az = 1.8f, .gx = 50};
    MPU6050_CalcAttitude(&d, 0.02f);
    assert(d.roll == 1 && d.pitch == 0);
    assert(Gesture_Recognize(&d) == GESTURE_UP);
    d.roll = 31;
    assert(Gesture_Recognize(&d) == GESTURE_RIGHT);
    d.roll = -61;
    assert(Gesture_Recognize(&d) == GESTURE_EMERGENCY_STOP);
}
