#ifndef GESTURE_H
#define GESTURE_H

#include "control_packet.h"
#include "mpu6050.h"

GestureType Gesture_Recognize(const MPU6050_Data *data);
const char *Gesture_GetName(GestureType gesture);

#endif
