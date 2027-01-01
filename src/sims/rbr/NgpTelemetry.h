// Receives the NGP physics plugin's UDP telemetry (layout: NgpPacket.h).
// Enable it in RichardBurnsRally.ini [NGP]: udpTelemetry=1, udpTelemetryEndpoints=127.0.0.1:<port>
#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <thread>

namespace es {

struct TelemetrySnapshot {
    bool  fresh = false;     // packets arriving and the simulation is advancing (not paused)
    float rpm = 0, throttle = 0, clutch = 0, speedKph = 0, handbrake = 0;
    float coolantC = 85;
    float brake = 0;                      // foot brake pedal 0..1
    float discC[2] = {-1000, -1000};      // front / rear brake disc temperature, C (mean of the axle's two); < -100 = none
    float raceTime = -1;                  // s on the stage's clock (the brakes' wear starts again when it does); < 0 = none
    int   gear = 1, carIndex = -1;
    float packetsPerSec = 0;
    uint64_t packetCount = 0;
    uint32_t totalSteps = 0;
};

class TelemetryReceiver {
public:
    ~TelemetryReceiver();
    enum class BrakeUnits { Auto, Fraction, Percent };
    enum class DiscUnits { Auto, Celsius, Kelvin };
    bool start(int port, BrakeUnits brakeUnits = BrakeUnits::Auto, DiscUnits discUnits = DiscUnits::Auto);
    void stop();
    TelemetrySnapshot get();
    int port() const { return port_; }

private:
    void Main();

    BrakeUnits brakeUnits_ = BrakeUnits::Auto;
    DiscUnits discUnits_ = DiscUnits::Auto;
    int port_ = 0;
    uintptr_t sock_ = ~(uintptr_t)0;
    std::atomic<bool> run_{false};
    std::thread thread_;

    std::mutex lock_;
    TelemetrySnapshot snap_;
    uint32_t lastSteps_ = 0;
    uint64_t lastAdvanceMs_ = 0;
    uint64_t rateWindowMs_ = 0;
    int rateCount_ = 0;
};

}
