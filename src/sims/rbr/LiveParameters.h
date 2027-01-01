#pragma once

#include "../../core/EngineTypes.h"
#include "NgpTelemetry.h"

// The worker publishes the input it sent to the synth. Rendered values come
// separately from Synth::status(), so smoothing and replay inference are visible.
struct LiveInput {
    es::EngineInput input;
    es::TelemetrySnapshot telemetry;
    int gameMode = -1;
    int cameraType = -1;
    int carSlot = -1;
    int cylinders = 0;
    bool fresh = false;
};

enum class ParameterGroup { Input, Camera, Engine, Motion, Settings };

template<class Row>
void InputParameters(const LiveInput& live, Row row)
{
    const auto& in = live.input;
    const auto& udp = live.telemetry;
    row(L"Source", L"%ls", in.source ? L"RBR replay" : L"NGP UDP");
    row(L"Fresh input", L"%ls", live.fresh ? L"Yes" : L"No");
    row(L"Synth active", L"%ls", in.active ? L"Yes" : L"No");
    row(L"Game mode", L"%d", live.gameMode);
    row(L"Car slot", L"%d", live.carSlot);
    row(L"Paused", L"%ls", in.paused ? L"Yes" : L"No");
    row(L"RPM", L"%.0f rpm", in.rpm);
    row(L"Speed", L"%.1f km/h", in.speedKph);
    row(L"Gear", L"%ls", in.gear == 0 ? L"Reverse" : in.gear == 1 ? L"Neutral" : std::to_wstring(in.gear - 1).c_str());
    row(L"Throttle", L"%.1f %%", in.throttle * 100);
    row(L"Clutch pedal", L"%.1f %%", in.clutch * 100);
    row(L"Brake pedal", L"%.1f %%", in.brake * 100);
    row(L"Handbrake", L"%.1f %%", in.handbrake * 100);
    row(L"Throttle confidence", L"%.2f", in.throttleConf);
    row(L"Clutch confidence", L"%.2f", in.clutchConf);
    row(L"Brake confidence", L"%.2f", in.brakeConf);
    row(L"Handbrake confidence", L"%.2f", in.handbrakeConf);
    row(L"Coolant", L"%.1f \u00B0C", in.coolantC);
    if (in.discC[0] > -100) row(L"Front disc (input)", L"%.1f \u00B0C", in.discC[0]);
    else row(L"Front disc (input)", L"Unavailable");
    if (in.discC[1] > -100) row(L"Rear disc (input)", L"%.1f \u00B0C", in.discC[1]);
    else row(L"Rear disc (input)", L"Unavailable");
    if (in.raceTime >= 0) row(L"Stage or replay time", L"%.3f s", in.raceTime);
    else row(L"Stage or replay time", L"Unavailable");
    row(L"Surface", L"%ls", in.surface == 1 ? L"Gravel" : L"Tarmac");
    row(L"Input timestamp", L"%.3f s", in.captureTime);
    row(L"Input seek ID", L"%u", in.seekId);
    row(L"UDP packet rate", L"%.0f packets/s", udp.packetsPerSec);
    row(L"UDP packets received", L"%llu", (unsigned long long)udp.packetCount);
    row(L"UDP physics steps", L"%u", udp.totalSteps);
}

template<class Row>
void CameraParameters(const LiveInput& live, const es::EngineStatus& s, Row row)
{
    const auto& in = live.input;
    const auto& f = in.camera;
    row(L"Game camera type", L"%d", live.cameraType);
    row(L"Camera frame available", L"%ls", f.valid ? L"Yes" : L"No");
    row(L"Input listener role", L"%hs", es::RoleName(f.role));
    row(L"Rendered listener role", L"%hs", es::RoleName((es::ListenerRole)s.role));
    row(L"Preset mount", L"%ls", f.micFromMount ? L"Yes" : L"No");
    row(L"Input cut ID", L"%u", f.cutId);
    row(L"Listener jump", L"%ls", in.listenerJump ? L"Yes" : L"No");
    row(L"Cuts / seeks rendered", L"%u / %u", s.cuts, s.seeks);
    if (s.listenerDistance >= 0) row(L"Rendered listener distance", L"%.2f m", s.listenerDistance);
    else row(L"Rendered listener distance", L"Unavailable");
    row(L"Distance scale past 5 m", L"%.0f %%", in.listenerNearer * 100);
    row(L"Out of range", L"%ls", s.outOfRange ? L"Yes" : L"No");
    row(L"Rendered pause", L"%ls", s.paused ? L"Yes" : L"No");
    if (!f.valid) return;
    row(L"Car position (X, Y, Z)", L"%.2f, %.2f, %.2f m", f.car.p.x, f.car.p.y, f.car.p.z);
    row(L"Car orientation (X, Y, Z, W)", L"%.3f, %.3f, %.3f, %.3f", f.car.q.x, f.car.q.y, f.car.q.z, f.car.q.w);
    row(L"Camera position (X, Y, Z)", L"%.2f, %.2f, %.2f m", f.mic.p.x, f.mic.p.y, f.mic.p.z);
    row(L"Camera orientation (X, Y, Z, W)", L"%.3f, %.3f, %.3f, %.3f", f.mic.q.x, f.mic.q.y, f.mic.q.z, f.mic.q.w);
    row(L"Camera roll measured", L"%ls", f.rollValid ? L"Yes" : L"No");
    row(L"Camera timestamp", L"%.3f s", f.captureTime);
    if (f.groundValid) row(L"Ground height", L"%.2f m", f.groundZ);
    else row(L"Ground height", L"Unavailable");
}

template<class Row>
void EngineParameters(const es::EngineStatus& s, Row row)
{
    row(L"RPM", L"%.0f rpm", s.rpm);
    row(L"Throttle", L"%.1f %%", s.throttle * 100);
    row(L"Boost (model)", L"%.1f %%", s.boost * 100);
    row(L"Output level", L"%.1f %%", s.level * 100);
    row(L"Gear", L"%ls", s.gear == 0 ? L"Reverse" : s.gear == 1 ? L"Neutral" : std::to_wstring(s.gear - 1).c_str());
    row(L"Anti-lag active", L"%ls", s.als ? L"Yes" : L"No");
    row(L"Rev limiter active", L"%ls", s.limiter ? L"Yes" : L"No");
    row(L"Intake manifold pressure", L"%.2f kPa", s.map / 1000);
    row(L"Indicated mean effective pressure", L"%.2f kPa", s.imep / 1000);
    row(L"Peak cylinder pressure", L"%.2f kPa", s.pmax / 1000);
    row(L"Cylinder 1 IMEP", L"%.2f kPa", s.imep0 / 1000);
    row(L"Cylinder 1 cycles", L"%d", s.cycles0);
    row(L"Exhaust manifold pressure", L"%.2f kPa", s.pExh / 1000);
    row(L"Exhaust gas sound speed", L"%.1f m/s", s.cExh);
    row(L"Cylinder exit temperature", L"%.1f K", s.tExit);
    row(L"Exhaust Mach (runner / collector / tail)", L"%.3f / %.3f / %.3f", s.machRunner, s.machOut, s.machTail);
    row(L"Maximum pipe Mach", L"%.3f", s.machMax);
    row(L"Intake mass flow", L"%.4f kg/s", s.intakeFlow);
    row(L"Volumetric efficiency", L"%.1f %%", s.ve * 100);
    row(L"Residual charge (mean / max)", L"%.1f / %.1f %%", s.residual * 100, s.residualMax * 100);
    row(L"Spark advance", L"%.1f\u00B0", s.spark);
    row(L"Knock retard", L"%.1f\u00B0", s.knockRetard);
    row(L"State clamps / valve outflow limits", L"%d / %d", s.clamps, s.outflowLimits);
    row(L"Clamp mass / energy", L"%.4g kg / %.4g J", s.clampMass, s.clampEnergy);
    row(L"Restrictor below numerical floor", L"%ls", s.restrictorFloor ? L"Yes" : L"No");
    row(L"Turbo or supercharger shaft speed", L"%.0f rpm", s.shaftRpm);
    row(L"Pressure ratio (compressor / turbine)", L"%.3f / %.3f", s.compressorPr, s.turbinePr);
    row(L"Wastegate", L"%.1f %%", s.wastegate * 100);
    row(L"Compressor map edge / non-convergence", L"%u / %u", s.mapEdge, s.turboNonConverged);
    row(L"Supercharger drive power", L"%.1f W", s.superchargerPower);
    row(L"Afterfire fuel / oxygen", L"%.4g / %.4g kg", s.afterfireFuel, s.afterfireOxygen);
    row(L"Afterfire events", L"%u", s.afterfireEvents);
    row(L"Last afterfire heat / cause", L"%.2f J / %hs", s.afterfireLastJ, s.afterfireCause);
    row(L"Output limiter minimum gain", L"%.3f", s.limiterMinGain);
    row(L"Output limiter samples held", L"%.1f %%", s.limiterShare * 100);
    row(L"Front brake wear", L"%.1f %%", s.brakeWear * 100);
    row(L"Front disc (model)", L"%.1f \u00B0C", s.brakeDiscC);
}

template<class Row>
void MotionParameters(const es::EngineMotion& m, int cylinders, Row row)
{
    row(L"Crank angle", L"%.1f\u00B0", m.crankDeg);
    row(L"Road speed", L"%.1f km/h", m.speedKph);
    row(L"Gear turns", L"%.3f", m.gearTurns);
    row(L"Fan phase / speed", L"%.3f / %.3f", m.fanBladePhase, m.fanSpeed);
    row(L"Diff fan phase / speed", L"%.3f / %.3f", m.diffFanBladePhase, m.diffFanSpeed);
    row(L"Pump phase / run", L"%.3f / %.3f", m.pumpPhase, m.pumpRun);
    row(L"Brake", L"%.1f %%", m.brake * 100);
    row(L"Exhaust pops", L"%u", m.exhaustPops);
    row(L"Bypass", L"%ls", m.bypass ? L"Open" : L"Closed");
    row(L"Surge", L"%ls", m.surge ? L"Yes" : L"No");
    for (int i = 0; i < cylinders && i < (int)m.cylinders.size(); ++i) {
        wchar_t label[32];
        swprintf_s(label, L"Cylinder %d (spark / burn)", i + 1);
        const auto& c = m.cylinders[i];
        row(label, L"%.1f\u00B0 / %.1f\u00B0 \u00B7 %ls", c.sparkDeg, c.burnDeg, c.fires ? L"Fires" : L"Cut");
    }
}
