#ifndef MSP_PROTOCOL_H
#define MSP_PROTOCOL_H

#include <stdint.h>

// 按 AETR 排列，实际通道顺序需在飞控端核对。
typedef enum {
    RC_ROLL, RC_PITCH, RC_THROTTLE, RC_YAW,
    RC_AUX1, RC_AUX2, RC_AUX3, RC_AUX4, RC_CHANNEL_COUNT
} RC_Channel;

#define RC_MIN 1000
#define RC_MID 1500
#define RC_MAX 2000
#define MSP_RC_FRAME_SIZE (6 + 2 * RC_CHANNEL_COUNT)

void MSP_BuildRawRC(const uint16_t channels[RC_CHANNEL_COUNT], uint8_t frame[MSP_RC_FRAME_SIZE]);

#endif
