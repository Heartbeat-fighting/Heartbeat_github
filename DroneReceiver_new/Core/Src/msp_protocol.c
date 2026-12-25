#include "msp_protocol.h"

#define MSP_SET_RAW_RC 200

void MSP_BuildRawRC(const uint16_t channels[RC_CHANNEL_COUNT], uint8_t frame[MSP_RC_FRAME_SIZE])
{
    frame[0] = '$';
    frame[1] = 'M';
    frame[2] = '<';
    frame[3] = RC_CHANNEL_COUNT * 2;
    frame[4] = MSP_SET_RAW_RC;

    for (int i = 0; i < RC_CHANNEL_COUNT; ++i) {
        frame[5 + 2 * i] = (uint8_t)channels[i];
        frame[6 + 2 * i] = (uint8_t)(channels[i] >> 8);
    }

    // MSP v1 的异或校验从长度字节开始。
    uint8_t checksum = 0;
    for (int i = 3; i < MSP_RC_FRAME_SIZE - 1; ++i) checksum ^= frame[i];
    frame[MSP_RC_FRAME_SIZE - 1] = checksum;
}
