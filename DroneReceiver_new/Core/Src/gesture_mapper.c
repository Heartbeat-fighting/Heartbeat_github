#include "gesture_mapper.h"
#include <math.h>

#define CENTER_MS       300u
#define UP_HOLD_MS       15u
#define SAMPLE_GAP_MS    80u
#define ARM_WINDOW_MS  5000u
#define LOW_HOLD_MS    1000u

// 原型使用固定的 RC 设定值，没有高度反馈。
#define RUN_THROTTLE   1700
#define LOW_THROTTLE   1100
#define THROTTLE_STEP    12
#define ANGLE_STEP       25

static ControlState state;
static uint32_t state_since;
static uint16_t throttle, roll, pitch;
static bool low_hold;
static uint32_t low_since;

static NRF_DataPacket last;
static bool connected;
static uint32_t last_rx;

static enum { WAIT_CENTER, CENTERING, READY, LIFTING } action;
static uint32_t action_since;

static void lock(void)
{
    state = LOCKED;
    throttle = RC_MIN;
    roll = pitch = RC_MID;
    low_hold = false;
    action = WAIT_CENTER;
}

void GestureMapper_Init(void)
{
    connected = false;
    lock();
}

ControlState GestureMapper_State(void)
{
    return state;
}

bool GestureMapper_LinkOK(uint32_t now)
{
    return connected && now - last_rx < SIGNAL_TIMEOUT_MS;
}

static void check_timeout(uint32_t now)
{
    // 收包、输出两处都检查，避免超时后的第一包覆盖上次接收时刻。
    if (!GestureMapper_LinkOK(now)) {
        GestureMapper_Init();
    } else if (state == ARM_REQUESTED && now - state_since >= ARM_WINDOW_MS) {
        lock();
    }
}

static bool valid_packet(const NRF_DataPacket *p)
{
    if (p->gesture > GESTURE_EMERGENCY_STOP && p->gesture != GESTURE_PROBE) return false;
    if (!isfinite(p->roll) || !isfinite(p->pitch) || !isfinite(p->az)) return false;
    if (p->gesture == GESTURE_EMERGENCY_STOP) return true;
    if (fabsf(p->roll) > STOP_DEG || fabsf(p->pitch) > STOP_DEG || fabsf(p->az) > 2) return false;

    if (p->gesture == GESTURE_UP || p->gesture == GESTURE_DOWN) {
        if (fabsf(p->roll) >= LEVEL_DEG || fabsf(p->pitch) >= LEVEL_DEG) return false;
        return p->gesture == GESTURE_UP ? p->az > UP_G : p->az < DOWN_G;
    }
    return true;
}

// 每次上抬前都要先稳定回中。手一直抬着时不能触发第二次。
static bool new_lift(const NRF_DataPacket *p, uint32_t now)
{
    bool level = p->gesture == GESTURE_HOVER && fabsf(p->roll) < CENTER_DEG
                 && fabsf(p->pitch) < CENTER_DEG;
    if (level && fabsf(p->az - 1) < 0.2f) {
        if (action == WAIT_CENTER || action == LIFTING) {
            action = CENTERING;
            action_since = now;
        }
        if (now - action_since >= CENTER_MS) action = READY;
        if (action == READY) action_since = now;
    } else if (action == READY && now - action_since <= SAMPLE_GAP_MS) {
        // 从平放到上抬会经过 1.2~1.5 g 的过渡区，允许短暂经过。
        if (p->gesture == GESTURE_UP) {
            action = LIFTING;
            action_since = now;
        } else if (!level || p->az < 1.2f) {
            action = WAIT_CENTER;
        }
    } else if (action == LIFTING && p->gesture == GESTURE_UP) {
        if (now - action_since < UP_HOLD_MS) return false;
        action = WAIT_CENTER;
        return true;
    } else {
        action = WAIT_CENTER;
    }
    return false;
}

bool GestureMapper_Update(const NRF_DataPacket *p, uint32_t now)
{
    check_timeout(now);
    if (!valid_packet(p)) return false;
    if (connected) {
        // 无符号减法允许序号从 UINT32_MAX 回到 0。
        uint32_t delta = p->seq - last.seq;
        if (delta == 0 || delta > UINT32_MAX / 2) return false;
        if (now - last_rx > SAMPLE_GAP_MS || delta != 1) action = WAIT_CENTER;
    }
    last = *p;
    last_rx = now;
    connected = true;

    if (p->gesture == GESTURE_EMERGENCY_STOP || p->gesture == GESTURE_PROBE) {
        lock();
    } else if (state == ACTIVE && p->gesture == GESTURE_DOWN) {
        state = LANDING;
    } else if (state == ARM_REQUESTED && p->gesture == GESTURE_DOWN) {
        lock();
    } else if ((state == LOCKED || state == ARM_REQUESTED) && new_lift(p, now)) {
        // 单向 MSP 链路只能发出 ARM 请求，无法确认飞控是否接受。
        state = state == LOCKED ? ARM_REQUESTED : ACTIVE;
        state_since = now;
    }
    return true;
}

static uint16_t approach(int current, int target, int step)
{
    if (target - current > step) return (uint16_t)(current + step);
    if (current - target > step) return (uint16_t)(current - step);
    return (uint16_t)target;
}

static int angle_rc(float degrees)
{
    if (degrees >= 45) return RC_MAX;
    if (degrees <= -45) return RC_MIN;
    return RC_MID + (int)(degrees * (500.0f / 45.0f));
}

// 每个 MSP 输出周期只走一步。收包快慢不再决定油门斜率。
void GestureMapper_GetRCChannels(uint16_t channels[RC_CHANNEL_COUNT], uint32_t now)
{
    check_timeout(now);
    if (state == ACTIVE) {
        bool fresh = now - last_rx <= SAMPLE_GAP_MS;
        bool move = fresh && last.gesture >= GESTURE_FORWARD && last.gesture <= GESTURE_RIGHT;
        roll = approach(roll, move ? angle_rc(last.roll) : RC_MID, ANGLE_STEP);
        pitch = approach(pitch, move ? angle_rc(last.pitch) : RC_MID, ANGLE_STEP);
        if (fresh) throttle = approach(throttle, RUN_THROTTLE, THROTTLE_STEP);
    } else if (state == LANDING) {
        roll = pitch = RC_MID;
        if (throttle > LOW_THROTTLE) throttle = approach(throttle, LOW_THROTTLE, THROTTLE_STEP);
        if (throttle <= LOW_THROTTLE) {
            if (!low_hold) low_since = now;
            low_hold = true;
            if (now - low_since >= LOW_HOLD_MS) lock();
        }
    }

    for (int i = 0; i < RC_CHANNEL_COUNT; ++i) channels[i] = RC_MID;
    channels[RC_ROLL] = roll;
    channels[RC_PITCH] = pitch;
    channels[RC_THROTTLE] = throttle;
    channels[RC_AUX1] = state == LOCKED ? RC_MIN : RC_MAX;
}
