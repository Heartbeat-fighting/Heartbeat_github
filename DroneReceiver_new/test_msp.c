#include <assert.h>
#include <string.h>
#include "msp_protocol.h"

// 保留最早联调用的八个通道值。此测试只在电脑上比较字节，不向串口发送。
void test_msp(void)
{
    const uint16_t rc[] = {1600, 1400, 1200, 1500, 1000, 1500, 1500, 1500};
    const uint8_t expected[] = {
        '$', 'M', '<', 0x10, 0xC8,
        0x40, 0x06, 0x78, 0x05, 0xB0, 0x04, 0xDC, 0x05,
        0xE8, 0x03, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xBC
    };
    uint8_t frame[MSP_RC_FRAME_SIZE];
    MSP_BuildRawRC(rc, frame);
    assert(sizeof frame == sizeof expected && !memcmp(frame, expected, sizeof expected));
}
