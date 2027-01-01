// The fields the synth reads from an NGP UDP telemetry packet, by byte offset: little-endian, packed, 32-bit fields.
// The packet starts with the stage (index, progress, race time, ...), then the driver's controls, then the car.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace es {
namespace ngp {

constexpr std::size_t kPacketSize = 664;

constexpr std::size_t kTotalSteps = 0;      // uint32, physics steps; stands still while the game is paused
constexpr std::size_t kRaceTime = 12;       // s
constexpr std::size_t kThrottle = 28;       // the pedals: 0..1 (the brake may come as a percentage)
constexpr std::size_t kBrake = 32;
constexpr std::size_t kHandbrake = 36;
constexpr std::size_t kClutch = 40;
constexpr std::size_t kGear = 44;           // int32, 0 reverse, 1 neutral, 2.. = 1st..
constexpr std::size_t kCarIndex = 56;       // int32, slot in Cars.ini
constexpr std::size_t kSpeed = 60;          // km/h or mph, as the game is set
constexpr std::size_t kRpm = 136;
constexpr std::size_t kCoolant = 144;       // engine coolant temperature, C or K
constexpr std::size_t kBrakeDisc = 188;     // disc temperature of the first wheel (LF, RF, LB, RB), C or K
constexpr std::size_t kWheelStride = 128;   // from one wheel's block to the next

template <typename T>
T Read(const char* packet, std::size_t offset)
{
    static_assert(sizeof(T) == 4, "every field is 32 bits");
    T v;
    std::memcpy(&v, packet + offset, sizeof(T));
    return v;
}

inline float DiscTemperature(const char* packet, int wheel) { return Read<float>(packet, kBrakeDisc + wheel * kWheelStride); }

}
}
