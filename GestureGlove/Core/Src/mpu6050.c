#include "mpu6050.h"
#include <math.h>

#define RAD_TO_DEG 57.2957795f
#define FILTER_TAU_S 0.49f
#define CAL_SAMPLES 64

static float bias_x, bias_y, bias_z;

static bool read_regs(I2C_HandleTypeDef *bus, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(bus, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            buf, len, 20) == HAL_OK;
}

static bool write_reg(I2C_HandleTypeDef *bus, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(bus, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1, 20) == HAL_OK;
}

bool MPU6050_Init(I2C_HandleTypeDef *bus)
{
    uint8_t id;
    if (!read_regs(bus, MPU6050_REG_WHO_AM_I, &id, 1) || id != 0x68) return false;
    if (!write_reg(bus, MPU6050_REG_PWR_MGMT_1, 0)) return false;
    HAL_Delay(100);

    // DLPF 开启后按 1 kHz / (9 + 1) 配置采样率。主循环实际周期另测。
    return write_reg(bus, MPU6050_REG_CONFIG, 0x03)
        && write_reg(bus, MPU6050_REG_SMPLRT_DIV, 9)
        && write_reg(bus, MPU6050_REG_GYRO_CONFIG, GYRO_RANGE_250)
        && write_reg(bus, MPU6050_REG_ACCEL_CONFIG, ACCEL_RANGE_2G);
}

static int16_t read_be16(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

bool MPU6050_ReadAll(I2C_HandleTypeDef *bus, MPU6050_Data *d)
{
    uint8_t raw[14];
    if (!read_regs(bus, MPU6050_REG_ACCEL_XOUT_H, raw, sizeof raw)) return false;
    // 包含温度在内的 14 字节全 0 或全 1 时，不能当作一次下压。
    if (raw[0] == 0 || raw[0] == 0xFF) {
        unsigned i = 1;
        while (i < sizeof raw && raw[i] == raw[0]) ++i;
        if (i == sizeof raw) return false;
    }

    // 中间两个字节是温度。保留 roll 和 pitch 供下一次滤波使用。
    d->ax = read_be16(raw) / 16384.0f;
    d->ay = read_be16(raw + 2) / 16384.0f;
    d->az = read_be16(raw + 4) / 16384.0f;
    d->gx = read_be16(raw + 8) / 131.0f - bias_x;
    d->gy = read_be16(raw + 10) / 131.0f - bias_y;
    d->gz = read_be16(raw + 12) / 131.0f - bias_z;
    return true;
}

bool MPU6050_Calibrate(I2C_HandleTypeDef *bus, MPU6050_Data *d)
{
    float sx = 0, sy = 0, sz = 0;
    bias_x = bias_y = bias_z = 0;
    for (int i = 0; i < CAL_SAMPLES; ++i) {
        HAL_Delay(10);
        if (!MPU6050_ReadAll(bus, d)) return false;
        // 手套平放、Z 轴朝上。运动中不更新陀螺仪零偏。
        if (fabsf(d->ax) > 0.15f || fabsf(d->ay) > 0.15f || fabsf(d->az - 1) > 0.15f
            || fabsf(d->gx) > 10 || fabsf(d->gy) > 10 || fabsf(d->gz) > 10) return false;
        sx += d->gx;
        sy += d->gy;
        sz += d->gz;
    }
    bias_x = sx / CAL_SAMPLES;
    bias_y = sy / CAL_SAMPLES;
    bias_z = sz / CAL_SAMPLES;
    d->roll = atan2f(d->ay, d->az) * RAD_TO_DEG;
    d->pitch = atan2f(-d->ax, sqrtf(d->ay * d->ay + d->az * d->az)) * RAD_TO_DEG;
    return true;
}

void MPU6050_CalcAttitude(MPU6050_Data *d, float dt)
{
    d->roll += d->gx * dt;
    d->pitch += d->gy * dt;

    // 上抬和下压时，加速度方向未必代表重力方向。
    float norm2 = d->ax * d->ax + d->ay * d->ay + d->az * d->az;
    if (norm2 < 0.85f * 0.85f || norm2 > 1.15f * 1.15f) return;

    float roll_acc = atan2f(d->ay, d->az) * RAD_TO_DEG;
    float pitch_acc = atan2f(-d->ax, sqrtf(d->ay * d->ay + d->az * d->az)) * RAD_TO_DEG;
    float k = dt / (FILTER_TAU_S + dt);
    d->roll += k * (roll_acc - d->roll);
    d->pitch += k * (pitch_acc - d->pitch);
}
