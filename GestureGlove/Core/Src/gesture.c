#include "gesture.h"
#include <math.h>

#define DIRECTION_DEG 15.0f

// 这里给单帧分类。一次上抬可能跨多帧，是否算新动作由接收端判断。
GestureType Gesture_Recognize(const MPU6050_Data *data)
{
    float roll = fabsf(data->roll);
    float pitch = fabsf(data->pitch);
    if (roll > STOP_DEG || pitch > STOP_DEG) return GESTURE_EMERGENCY_STOP;

    if (roll < LEVEL_DEG && pitch < LEVEL_DEG) {
        if (data->az > UP_G) return GESTURE_UP;
        if (data->az < DOWN_G) return GESTURE_DOWN;
    }

    if (pitch > DIRECTION_DEG && roll < DIRECTION_DEG)
        return data->pitch > 0 ? GESTURE_FORWARD : GESTURE_BACKWARD;
    if (roll > DIRECTION_DEG && pitch < DIRECTION_DEG)
        return data->roll > 0 ? GESTURE_RIGHT : GESTURE_LEFT;
    if (roll < CENTER_DEG && pitch < CENTER_DEG) return GESTURE_HOVER;
    return GESTURE_NONE;
}

const char *Gesture_GetName(GestureType gesture)
{
    switch (gesture) {
        case GESTURE_HOVER:          return "center";
        case GESTURE_FORWARD:        return "forward";
        case GESTURE_BACKWARD:       return "backward";
        case GESTURE_LEFT:           return "left";
        case GESTURE_RIGHT:          return "right";
        case GESTURE_UP:             return "up";
        case GESTURE_DOWN:           return "down";
        case GESTURE_EMERGENCY_STOP: return "stop";
        case GESTURE_PROBE:          return "probe";
        default:                     return "none";
    }
}
