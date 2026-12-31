// Generates golden vectors for flybrix-proto using the firmware's OWN cobs.h / cobs.cpp.
//
// Build and run via scripts/gen-golden.sh (needs g++ and a flybrix-firmware checkout).
//
// Output, one vector per line: <name> <payload_hex> <frame_hex>
//   payload = the bytes AFTER the checksum (what the firmware's parser sees: type, mask, fields).
//   frame   = the bytes on the wire (checksum + payload, COBS encoded, 0x00 terminated).
// Lines starting with '#' are observations about firmware behaviour, not vectors.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cobs.h"

static void hex(const uint8_t* d, size_t n) {
    for (size_t i = 0; i < n; ++i) printf("%02x", d[i]);
    if (!n) printf("-");
}

// Collects the same bytes that are appended to the CobsPayload, so the expected
// payload can be printed next to the encoded frame.
template <std::size_t N>
struct Both {
    CobsPayload<N> p;
    uint8_t raw[N + 8];
    size_t n = 0;
    template <class T>
    void add(T v) {
        p.Append(v);
        memcpy(raw + n, &v, sizeof(T));
        n += sizeof(T);
    }
};

template <std::size_t N>
static void emit(const char* name, Both<N>& b) {
    auto pkg = b.p.Encode();
    printf("%s ", name);
    hex(b.raw, b.n);
    printf(" ");
    hex(pkg.data, pkg.length);
    printf("\n");
    // Round-trip through the firmware's own reader; it must accept the frame and yield the same payload.
    CobsReader<1000> r;
    for (size_t i = 0; i < pkg.length; ++i) r.AppendToBuffer((char)pkg.data[i]);
    if (!r.IsDone()) {
        fprintf(stderr, "%s: firmware reader rejected its own frame\n", name);
        exit(1);
    }
    uint8_t back[1100];
    size_t k = 0;
    while (r.CanContain<uint8_t>()) r.ParseInto(back[k++]);
    if (k != b.n || memcmp(back, b.raw, k)) {
        fprintf(stderr, "%s: round trip mismatch\n", name);
        exit(1);
    }
}

int main() {
    {  // SET_SERIAL_RC (command bit 18): type=1, mask, enabled, throttle, pitch, roll, yaw, auxmask
        Both<64> b;
        b.add<uint8_t>(1); b.add<uint32_t>(1u << 18); b.add<uint8_t>(1);
        b.add<int16_t>(1000); b.add<int16_t>(-100); b.add<int16_t>(200); b.add<int16_t>(0);
        b.add<uint8_t>(1);
        emit("set_serial_rc_basic", b);
    }
    {  // all zero: exercises runs of 0x00 in the payload
        Both<64> b;
        b.add<uint8_t>(1); b.add<uint32_t>(1u << 18); b.add<uint8_t>(0);
        for (int i = 0; i < 4; ++i) b.add<int16_t>(0);
        b.add<uint8_t>(0);
        emit("set_serial_rc_zeros", b);
    }
    {  // full-scale values and all six aux bits
        Both<64> b;
        b.add<uint8_t>(1); b.add<uint32_t>(1u << 18); b.add<uint8_t>(1);
        b.add<int16_t>(4095); b.add<int16_t>(-2047); b.add<int16_t>(2047); b.add<int16_t>(-2047);
        b.add<uint8_t>(0x3f);
        emit("set_serial_rc_extremes", b);
    }
    {  // SET_STATE_MASK (14) + SET_STATE_DELAY (15) + SET_SERIAL_RC (18); fields follow in ascending bit order
        Both<64> b;
        b.add<uint8_t>(1); b.add<uint32_t>((1u << 14) | (1u << 15) | (1u << 18));
        b.add<uint32_t>((1u << 0) | (1u << 1) | (1u << 2) | (1u << 23) | (1u << 24) | (1u << 25));
        b.add<uint16_t>(50);
        b.add<uint8_t>(1); b.add<int16_t>(2048); b.add<int16_t>(0); b.add<int16_t>(0); b.add<int16_t>(0); b.add<uint8_t>(1);
        emit("combined_state_mask_delay_serial_rc", b);
    }
    {  // REQ_RESPONSE (0, no data) + REQ_ENABLE_ITERATION (4) + SET_COMMAND_OVERRIDE (13) + SET_COMMAND_SOURCES (25)
        Both<64> b;
        b.add<uint8_t>(1); b.add<uint32_t>((1u << 0) | (1u << 4) | (1u << 13) | (1u << 25));
        b.add<uint8_t>(1); b.add<uint8_t>(0); b.add<uint8_t>(1);
        emit("req_response_enable_iter_override_sources", b);
    }
    {  // State message (type 0): MICROS(0) STATUS(1) V0(2) KINE_ANGLE(23) KINE_RATE(24) KINE_ALTITUDE(25)
        Both<128> b;
        b.add<uint8_t>(0); b.add<uint32_t>((1u << 0) | (1u << 1) | (1u << 2) | (1u << 23) | (1u << 24) | (1u << 25));
        b.add<uint32_t>(1234567); b.add<uint16_t>(1u << 10); b.add<uint16_t>(2900);
        b.add<float>(0.05f); b.add<float>(-0.1f); b.add<float>(1.5f);   // angle: pitch, roll, yaw (rad)
        b.add<float>(0.0f); b.add<float>(0.25f); b.add<float>(-0.5f);   // rate: pitch, roll, yaw (rad/s)
        b.add<float>(0.75f);                                            // altitude (m)
        emit("state_angle_rate_alt", b);
    }
    {  // Additive safety state extension (bit 27): protocol version, then flybrix-core mode
        Both<32> b;
        b.add<uint8_t>(0); b.add<uint32_t>(1u << 27);
        b.add<uint8_t>(1); b.add<uint8_t>(2);
        emit("state_safety_failsafe", b);
    }
    {  // Response (type 255): echoed mask, then the ack bits
        Both<12> b;
        b.add<uint8_t>(255); b.add<uint32_t>((1u << 0) | (1u << 18)); b.add<uint32_t>(1u << 18);
        emit("response_serial_rc_ack", b);
    }
    // COBS block boundaries. Payload bytes cycle 1..255 (never 0); the checksum byte is prepended by the firmware.
    for (int n : {252, 253, 254, 255, 508}) {
        Both<1000> b;
        for (int i = 0; i < n; ++i) b.add<uint8_t>((uint8_t)(1 + (i % 255)));
        char name[40];
        snprintf(name, sizeof name, "cobs_run_%d", n);
        emit(name, b);
    }
    {  // zeros placed across block boundaries
        Both<1000> b;
        for (int i = 0; i < 300; ++i) b.add<uint8_t>((i % 100 == 99) ? 0 : (uint8_t)(1 + (i % 250)));
        emit("cobs_mixed_300", b);
    }
    {  // checksum only
        Both<8> b;
        emit("empty_payload", b);
    }

    // Behaviour of the firmware reader after a corrupted frame (observation, not a vector).
    {
        CobsPayload<64> p;
        p.Append(uint8_t(1)); p.Append(uint32_t(1u << 18)); p.Append(uint8_t(1));
        p.Append(int16_t(1000)); p.Append(int16_t(0)); p.Append(int16_t(0)); p.Append(int16_t(0)); p.Append(uint8_t(1));
        auto good = p.Encode();
        uint8_t bad[64];
        memcpy(bad, good.data, good.length);
        bad[5] ^= 0x10;  // payload bit flip, so the XOR checksum fails
        for (int prefix = 0; prefix < 2; ++prefix) {
            CobsReader<1000> r;
            for (size_t i = 0; i < good.length; ++i) r.AppendToBuffer((char)bad[i]);
            bool bad_done = r.IsDone();
            if (prefix) r.AppendToBuffer(0);
            for (size_t i = 0; i < good.length; ++i) r.AppendToBuffer((char)good.data[i]);
            printf("#reader_after_bad_frame leading_zero_before_next=%d bad_accepted=%d next_good_accepted=%d\n", prefix, (int)bad_done, (int)r.IsDone());
        }
    }
    return 0;
}
