#include "NgpTelemetry.h"
#include <algorithm>
#define NOMINMAX

#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include "NgpPacket.h"

#pragma comment(lib, "ws2_32.lib")

namespace es {

TelemetryReceiver::~TelemetryReceiver() { stop(); }

bool TelemetryReceiver::start(int port, BrakeUnits brakeUnits, DiscUnits discUnits)
{
    stop();
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;

    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) { WSACleanup(); return false; }
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u_short)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    DWORD timeoutMs = 100;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
    if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        closesocket(s);
        WSACleanup();
        return false;
    }

    port_ = port;
    {
        std::lock_guard<std::mutex> g(lock_);
        snap_ = TelemetrySnapshot{};
        lastSteps_ = 0;
        lastAdvanceMs_ = 0;
        rateCount_ = 0;
        rateWindowMs_ = GetTickCount64();
    }
    brakeUnits_ = brakeUnits;
    discUnits_ = discUnits;
    sock_ = (uintptr_t)s;
    run_ = true;
    thread_ = std::thread([this] { Main(); });
    return true;
}

void TelemetryReceiver::stop()
{
    if (!run_) return;
    run_ = false;
    if (thread_.joinable()) thread_.join();
    closesocket((SOCKET)sock_);
    sock_ = ~(uintptr_t)0;
    WSACleanup();
}

void TelemetryReceiver::Main()
{
    char buf[2048];
    bool percentPedal = brakeUnits_ == BrakeUnits::Percent;
    while (run_) {
        int n = recv((SOCKET)sock_, buf, sizeof(buf), 0);
        uint64_t now = GetTickCount64();
        std::lock_guard<std::mutex> g(lock_);
        if (n >= (int)ngp::kPacketSize) {
            const auto f = [&buf](size_t offset) { return ngp::Read<float>(buf, offset); };
            snap_.rpm = f(ngp::kRpm);
            snap_.throttle = f(ngp::kThrottle);
            snap_.clutch = f(ngp::kClutch);
            snap_.handbrake = f(ngp::kHandbrake);
            // The SDK does not give units: accept Kelvin or Celsius.
            float cool = f(ngp::kCoolant);
            if (cool > 200.0f) cool -= 273.15f;
            if (cool >= -40.0f && cool <= 160.0f) snap_.coolantC = cool;
            // Once the sender identifies itself as percent, keep that scale through light braking.
            const float pedal = f(ngp::kBrake);
            if (brakeUnits_ == BrakeUnits::Auto && pedal > 1.1f && pedal <= 100) percentPedal = true;
            snap_.brake = pedal >= 0 && pedal <= 100 ? std::min(1.0f, percentPedal ? pedal / 100 : pedal) : 0;
            const float race = f(ngp::kRaceTime);
            snap_.raceTime = race >= 0 && race < 1e6f ? race : -1.0f;
            // Brake discs: the same unit question as the coolant (Kelvin or Celsius); an axle's two discs averaged.
            const float disc[2] = {0.5f * (ngp::DiscTemperature(buf, 0) + ngp::DiscTemperature(buf, 1)),
                                   0.5f * (ngp::DiscTemperature(buf, 2) + ngp::DiscTemperature(buf, 3))};
            for (int a = 0; a < 2; ++a) {
                float d = disc[a];
                if (discUnits_ == DiscUnits::Kelvin || (discUnits_ == DiscUnits::Auto && d > 250.0f && f(ngp::kCoolant) > 200.0f)) d -= 273.15f;   // Kelvin like the coolant
                snap_.discC[a] = d > -60.0f && d < 1300.0f && d != 0.0f ? d : -1000.0f;
            }
            snap_.gear = ngp::Read<int32_t>(buf, ngp::kGear);
            snap_.speedKph = f(ngp::kSpeed);
            snap_.carIndex = ngp::Read<int32_t>(buf, ngp::kCarIndex);
            const uint32_t steps = ngp::Read<uint32_t>(buf, ngp::kTotalSteps);
            snap_.totalSteps = steps;
            if (++snap_.packetCount == 1 || steps != lastSteps_) {
                lastSteps_ = steps;
                lastAdvanceMs_ = now;
            }
            ++rateCount_;
        }
        if (now - rateWindowMs_ >= 1000) {
            snap_.packetsPerSec = rateCount_ * 1000.0f / (float)(now - rateWindowMs_);
            rateCount_ = 0;
            rateWindowMs_ = now;
        }
        // Paused game keeps sending the same step counter: treat as stale so the sound fades.
        snap_.fresh = snap_.packetCount != 0 && now - lastAdvanceMs_ < 250;
    }
}

TelemetrySnapshot TelemetryReceiver::get()
{
    std::lock_guard<std::mutex> g(lock_);
    snap_.fresh = snap_.fresh && GetTickCount64() - lastAdvanceMs_ < 250;
    return snap_;
}

}
