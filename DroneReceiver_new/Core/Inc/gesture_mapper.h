#ifndef GESTURE_MAPPER_H
#define GESTURE_MAPPER_H

#include <stdbool.h>
#include "control_packet.h"
#include "msp_protocol.h"

#define RC_PERIOD_MS 20u
#define SIGNAL_TIMEOUT_MS 500u

typedef enum { LOCKED, ARM_REQUESTED, ACTIVE, LANDING } ControlState;

void GestureMapper_Init(void);
bool GestureMapper_Update(const NRF_DataPacket *packet, uint32_t now);
void GestureMapper_GetRCChannels(uint16_t channels[RC_CHANNEL_COUNT], uint32_t now);
ControlState GestureMapper_State(void);
bool GestureMapper_LinkOK(uint32_t now);

#endif
