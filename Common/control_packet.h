#ifndef CONTROL_PACKET_H
#define CONTROL_PACKET_H

#include <stddef.h>
#include <stdint.h>

// 手套端分类和接收端检查使用相同的单位和阈值。
#define CENTER_DEG 5.0f
#define LEVEL_DEG 30.0f
#define STOP_DEG 60.0f
#define UP_G 1.5f
#define DOWN_G 0.5f

typedef enum {
    GESTURE_NONE = 0,
    GESTURE_HOVER,
    GESTURE_FORWARD,
    GESTURE_BACKWARD,
    GESTURE_LEFT,
    GESTURE_RIGHT,
    GESTURE_UP,
    GESTURE_DOWN,
    GESTURE_EMERGENCY_STOP,
    GESTURE_PROBE = 0xFE   // 仅测试无线链路，接收端保持上锁
} GestureType;

// 两端均为小端 STM32。明确写出原有的 3 个填充字节，避免发送栈上的残留值。
typedef struct {
    uint8_t gesture;
    uint8_t reserved[3];
    float roll;        // deg
    float pitch;       // deg
    float az;          // g
    uint32_t seq;      // 每次尝试发送时递增，不代表毫秒
} NRF_DataPacket;

_Static_assert(sizeof(NRF_DataPacket) == 20, "packet size");
_Static_assert(offsetof(NRF_DataPacket, gesture) == 0, "gesture offset");
_Static_assert(offsetof(NRF_DataPacket, roll) == 4, "roll offset");
_Static_assert(offsetof(NRF_DataPacket, pitch) == 8, "pitch offset");
_Static_assert(offsetof(NRF_DataPacket, az) == 12, "az offset");
_Static_assert(offsetof(NRF_DataPacket, seq) == 16, "sequence offset");

#endif
