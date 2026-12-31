// Links the generated header against the flybrix-core staticlib and exercises the C ABI.
// Run via scripts/ffi-smoke.sh (host build). Proves: the header compiles as C++, the symbols exist,
// struct sizes match Rust, and the arming / failsafe behaviour is reachable from C++.
#include <cstdio>
#include <cstdlib>

#include "flybrix_core.h"

static_assert(sizeof(FbSetpoint) == 8, "FbSetpoint layout");
static_assert(sizeof(FbLimits) == 20, "FbLimits layout");
static_assert(sizeof(FbCore) == 48, "FbCore layout");
static_assert(alignof(FbCore) == 4, "FbCore alignment");
static_assert(FB_COMMAND_SET_SERIAL_RC == 18, "SET_SERIAL_RC command bit");
static_assert(FB_SERIAL_RC_BODY_LEN == 10, "SET_SERIAL_RC body length");
static_assert(FB_STATE_SAFETY == 27, "safety state bit");
static_assert(FB_SAFETY_PROTOCOL_VERSION == 1, "safety protocol version");

#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main() {
    CHECK(fb_core_abi_version() == FB_CORE_ABI_VERSION);

    FbLimits limits;
    fb_core_limits_default(&limits);
    CHECK(fb_core_limits_valid(&limits) == 1);
    limits.timeout_us = 100000;  // 100 ms link timeout

    static FbCore core;  // static allocation, as it would be on the Teensy
    CHECK(fb_core_init(&core, &limits) == 1);

    // Negative throttle cannot satisfy the arming interlock.
    FbSetpoint sp = {-1, 0, 0, 0}, out = {1, 1, 1, 1};
    uint32_t t = 1000000;
    fb_core_on_setpoint(&core, t, &sp, 0);
    t += 20000;
    fb_core_on_setpoint(&core, t, &sp, 1);
    CHECK(fb_core_step(&core, t, &out) == FB_MODE_DISARMED);

    // Arm switch low, then high with throttle low.
    sp = {0, 0, 0, 0};
    fb_core_on_setpoint(&core, t, &sp, 0);
    t += 20000;
    fb_core_on_setpoint(&core, t, &sp, 1);
    CHECK(fb_core_step(&core, t, &out) == FB_MODE_ARMED);

    // Fly at an out-of-range request for two seconds at 50 Hz (throttle slews up at 2000 counts/s); output must be clamped.
    sp = {4095, -2047, 2047, 2047};
    for (int i = 0; i < 100; ++i) {
        t += 20000;
        fb_core_on_setpoint(&core, t, &sp, 1);
        for (int k = 0; k < 6; ++k) fb_core_step(&core, t + k * 3125, &out);
    }
    CHECK(out.throttle == limits.max_throttle);
    CHECK(out.pitch == -(int)limits.max_tilt);
    CHECK(out.roll == (int)limits.max_tilt);

    // Link goes silent: failsafe, then disarmed after the ramp.
    t += 200000;
    CHECK(fb_core_step(&core, t, &out) == FB_MODE_FAILSAFE);
    for (int i = 0; i < 2000 && fb_core_mode(&core) != FB_MODE_DISARMED; ++i) {
        t += 3125;
        fb_core_step(&core, t, &out);
    }
    CHECK(fb_core_mode(&core) == FB_MODE_DISARMED);
    CHECK(out.throttle == 0 && out.pitch == 0 && out.roll == 0 && out.yaw == 0);

    // Kill switch.
    fb_core_kill(&core);
    CHECK(fb_core_mode(&core) == FB_MODE_DISARMED);

    std::printf("ffi smoke ok (sizeof FbCore = %zu)\n", sizeof(FbCore));
    return 0;
}
