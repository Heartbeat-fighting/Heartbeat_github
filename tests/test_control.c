#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "gesture.h"
#include "gesture_mapper.h"

void test_imu(void);
void test_radio(void);
void test_msp(void);

static uint32_t now, seq;
static uint16_t rc[RC_CHANNEL_COUNT];
static bool show_trace;

static void trace(const char *event)
{
    const char *states[] = {"LOCKED", "ARM_REQUESTED", "ACTIVE", "LANDING"};
    if (show_trace) {
        printf("%4lu ms  %-26s %-14s T=%u AUX1=%u\n", (unsigned long)now, event,
               states[GestureMapper_State()], rc[RC_THROTTLE], rc[RC_AUX1]);
    }
}

static void reset(void)
{
    now = seq = 0;
    GestureMapper_Init();
    GestureMapper_GetRCChannels(rc, now);
}

// 一个正常周期包含一帧手套数据和一次 RC 输出。
static void sample(float az, float roll)
{
    MPU6050_Data data = {.az = az, .roll = roll};
    NRF_DataPacket p = {.gesture = Gesture_Recognize(&data), .az = az, .roll = roll, .seq = seq++};
    now += RC_PERIOD_MS;
    assert(GestureMapper_Update(&p, now));
    GestureMapper_GetRCChannels(rc, now);
}

static void center(void)
{
    for (int i = 0; i < 16; ++i) sample(1, 0);
}

static void lift(void)
{
    sample(1.7f, 0);
    sample(1.7f, 0);
}

static void start(void)
{
    center();
    lift();
    assert(GestureMapper_State() == ARM_REQUESTED && rc[RC_THROTTLE] == 1000);
    center();
    lift();
    assert(GestureMapper_State() == ACTIVE && rc[RC_THROTTLE] == 1012);
}

static void assert_locked(void)
{
    assert(GestureMapper_State() == LOCKED);
    assert(rc[RC_THROTTLE] == 1000 && rc[RC_AUX1] == 1000);
    assert(rc[RC_ROLL] == 1500 && rc[RC_PITCH] == 1500);
}

static void test_sequence(void)
{
    reset();
    trace("boot");
    lift();
    assert_locked();
    trace("UP before center");
    center();
    lift();
    trace("first lift");
    for (int i = 0; i < 20; ++i) sample(1.7f, 0);
    assert(GestureMapper_State() == ARM_REQUESTED && rc[RC_THROTTLE] == 1000);
    trace("same lift, 20 more frames");
    center();
    lift();
    assert(rc[RC_THROTTLE] == 1012 && rc[RC_AUX1] == 2000);
    trace("center then second lift");
    for (int i = 0; i < 58; ++i) sample(1, 0);
    assert(rc[RC_THROTTLE] == 1700);
    trace("fixed throttle reached");
    sample(1, 45);
    assert(rc[RC_ROLL] == 1525);
    sample(0.3f, 0);
    trace("one DOWN frame");
    for (int i = 0; i < 49; ++i) sample(1, 0);
    assert(rc[RC_THROTTLE] == 1100 && GestureMapper_State() == LANDING);
    trace("low hold begins");
    for (int i = 0; i < 49; ++i) sample(1, 0);
    assert(GestureMapper_State() == LANDING);
    sample(1, 0);
    assert_locked();
    trace("held low for 1 s");
}

static void test_gates(void)
{
    reset();
    center();
    sample(1.7f, 0);
    sample(1, 0);
    assert_locked();
    center();
    sample(1.7f, 0);
    seq++; // 丢一帧，打断上抬确认
    sample(1.7f, 0);
    assert_locked();
    center();
    sample(1.3f, 0); // 腕部加速度逐渐上升，越过静止区后才到 UP
    lift();
    assert(GestureMapper_State() == ARM_REQUESTED);
    for (int i = 0; i < 250; ++i) sample(1, 0);
    assert_locked();

    reset();
    center();
    for (int i = 0; i < 5; ++i) sample(1.3f, 0);
    lift();
    assert_locked(); // 过渡区停留过久

    reset();
    start();
    sample(0.3f, 0);
    assert(rc[RC_THROTTLE] == 1012); // 低于 1100 时，DOWN 不能提高油门
    sample(1, 65);
    assert_locked();
    lift();
    assert_locked();

    reset();
    start();
    for (int i = 0; i < 10; ++i) {
        NRF_DataPacket p = {.gesture = GESTURE_HOVER, .az = 1, .seq = seq++};
        assert(GestureMapper_Update(&p, now));
    }
    assert(rc[RC_THROTTLE] == 1012);
    sample(1, 0);
    assert(rc[RC_THROTTLE] == 1024); // 一次输出周期只增加一步
    GestureMapper_GetRCChannels(rc, now + 499);
    assert(rc[RC_THROTTLE] == 1024 && GestureMapper_LinkOK(now + 499));
    GestureMapper_GetRCChannels(rc, now + 500);
    assert_locked();
}

static void test_link(void)
{
    reset();
    start();
    NRF_DataPacket bad = {.gesture = 255, .seq = seq};
    uint32_t last = now;
    for (int i = 1; i <= 25; ++i) {
        now += RC_PERIOD_MS;
        assert(!GestureMapper_Update(&bad, now));
        GestureMapper_GetRCChannels(rc, now);
    }
    assert(now - last == 500 && !GestureMapper_LinkOK(now));
    assert_locked();

    reset();
    start();
    NRF_DataPacket p = {.gesture = GESTURE_UP, .az = 1.7f, .seq = seq - 1};
    assert(!GestureMapper_Update(&p, now + 20)); // 重复
    --p.seq;
    assert(!GestureMapper_Update(&p, now + 40)); // 乱序
    p.seq = seq;
    p.roll = NAN;
    assert(!GestureMapper_Update(&p, now + 60));
    p.roll = 0;
    p.az = 1;
    assert(!GestureMapper_Update(&p, now + 80));
    GestureMapper_GetRCChannels(rc, now + 100);
    assert(rc[RC_THROTTLE] == 1012);
    p.az = 1.7f;
    p.seq = 0; // 发送端重启，第一帧恰好在超时后到达
    assert(GestureMapper_Update(&p, now + 501));
    GestureMapper_GetRCChannels(rc, now + 501);
    assert_locked();

    reset();
    now = UINT32_MAX - 450;
    seq = UINT32_MAX - 7;
    start();
    p.seq = seq;
    p.gesture = GESTURE_PROBE;
    p.az = 1;
    assert(GestureMapper_Update(&p, now + 20));
    GestureMapper_GetRCChannels(rc, now + 20);
    assert_locked();
    assert(GestureMapper_LinkOK(now + 20));
}

int main(int argc, char **argv)
{
    show_trace = argc > 1 && !strcmp(argv[1], "--trace");
    test_imu();
    puts("PASS  I2C errors, calibration, complementary filter, gestures");
    test_radio();
    puts("PASS  SPI register data, ACK/no ACK, timeout, 3 queued packets");
    test_msp();
    puts("PASS  MSP frame (22 bytes)");
    test_sequence();
    test_gates();
    test_link();
    puts("PASS  gesture timing, stop, landing, stale packets, timeout, wraparound");
    return 0;
}
