#include <climits>
#include "Preset.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>

namespace es {

float Preset::torqueAt(float rpm) const
{
    size_t n = std::min(torqueRpm.size(), torqueCurve.size());
    if (n == 0) return 1.0f;
    if (rpm <= torqueRpm[0]) return torqueCurve[0];
    for (size_t i = 1; i < n; ++i) {
        if (rpm <= torqueRpm[i]) {
            float t = (rpm - torqueRpm[i - 1]) / std::max(1.0f, torqueRpm[i] - torqueRpm[i - 1]);
            return torqueCurve[i - 1] + t * (torqueCurve[i] - torqueCurve[i - 1]);
        }
    }
    return torqueCurve[n - 1];
}

static std::string Trim(const std::string& s)
{
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

static std::string Lower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return (char)std::tolower(c); });
    return s;
}

// The whole of s as one finite number (atof read "0.08x" as 0.08, "abc" as 0 and "nan" as NaN).
static bool ParseFloat(const std::string& s, float& out)
{
    std::string t = Trim(s);
    if (t.empty()) return false;
    char* end = nullptr;
    float v = std::strtof(t.c_str(), &end);
    if (end != t.c_str() + t.size() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

static std::vector<float> FloatList(const std::string& v, bool& ok)
{
    std::vector<float> out;
    std::stringstream ss(v);
    std::string item;
    while (std::getline(ss, item, ',')) {
        item = Trim(item);
        if (item.empty()) continue;
        float x;
        if (ParseFloat(item, x)) out.push_back(x); else ok = false;
    }
    return out;
}

bool Preset::UseShaftTurbo() const
{
    if (turboModel >= 0) return turboModel == 1;
    if (!(turboInertia > 0)) return false;
    bool compressor = false, turbine = false;
    for (const auto& row : network) {
        compressor |= row.first == "turbo.compressormap";
        turbine |= row.first == "turbo.turbinemap";
    }
    return compressor && turbine;
}

// Validate before indexing by physical cylinder number. Output is optional for validation alone.
static bool FiringOrderAngles(const Preset& p, std::vector<float>* angles)
{
    const size_t n = p.firingOrder.size();
    if (n == 0) return p.firingIntervals.empty();
    if (n > 16 || (!p.firingIntervals.empty() && p.firingIntervals.size() != n)) return false;
    bool seen[16] = {};
    std::vector<float> result(n);
    double angle = 0;
    for (size_t i = 0; i < n; ++i) {
        const float cylinder = p.firingOrder[i];
        if (!(cylinder >= 1 && cylinder <= n) || std::floor(cylinder) != cylinder) return false;
        const int index = (int)cylinder - 1;
        if (seen[index] || angle >= 720) return false;
        seen[index] = true;
        result[index] = (float)angle;
        const double gap = p.firingIntervals.empty() ? 720.0 / n : p.firingIntervals[i];
        if (!(gap > 0 && gap <= 720)) return false;
        angle += gap;
    }
    if (std::fabs(angle - 720) > 0.01) return false;
    if (angles) *angles = std::move(result);
    return true;
}

void NormalizePreset(Preset& p)
{
    if (!p.firingOrder.empty()) FiringOrderAngles(p, &p.firingAngles);
    // Keep per-cylinder arrays consistent with the firing order.
    size_t n = p.firingAngles.size();
    if (n == 0) return;
    p.cylinderTrim.resize(n, 1.0f);
    if (p.gearTeeth.empty()) p.gearTeeth.push_back(20);
    if (p.simGearRatios.empty()) p.simGearRatios.push_back(1.0f);
}

static bool ValidatePreset(const Preset& p, std::string& err, std::vector<PresetField>* fields)
{
    std::string bad;
    auto num = [](float v) { char s[32]; std::snprintf(s, sizeof s, "%g", v); return std::string(s); };
    // lo < v <= hi (open below) or lo <= v <= hi.
    auto range = [&](const char* key, float v, float lo, float hi, bool openLo) {
        if (fields) {
            const auto lower = Lower(key);
            for (auto& field : *fields)
                if (field.kind == PresetField::Number && Lower(field.key) == lower)
                    field.limits = std::make_pair(openLo ? std::nextafter(lo, hi) : lo, hi);
        }
        if (std::isfinite(v) && (openLo ? v > lo : v >= lo) && v <= hi) return;
        bad += std::string(bad.empty() ? "" : "; ") + key + " " + num(v) + " (want " + (openLo ? "over " : "") + num(lo) + ".." + num(hi) + ")";
    };
    auto list = [&](const char* key, const std::vector<float>& v, float lo, float hi, bool openLo) {
        for (float x : v) { size_t was = bad.size(); range(key, x, lo, hi, openLo); if (bad.size() != was) break; }
    };
    const size_t n = p.firingAngles.size();
    if (!FiringOrderAngles(p, nullptr))
        bad += "firingOrder must list each cylinder once; firingIntervals need one positive gap per firing and must sum to 720 degrees";
    if (n < 1 || n > 16) bad += std::string(bad.empty() ? "" : "; ") + "firingAngles: " + std::to_string(n) + " cylinders (want 1..16)";
    list("firingAngles", p.firingAngles, -1440, 1440, false);
    if (p.cylinderTrim.size() < n)
        bad += std::string(bad.empty() ? "" : "; ") + "cylinderTrim shorter than firingAngles";
    list("cylinderTrim", p.cylinderTrim, 0, 10, false);
    range("bore", p.bore, 0.02f, 0.3f, false);
    range("bendLoss", p.bendLoss, 0, 10, false);
    if (p.shape != 0 && p.shape != 1)
        bad += std::string(bad.empty() ? "" : "; ") + "shape must be 0 or 1";
    range("exhaustWallMm", p.exhaustWallMm, 0.3f, 20, false);
    range("bodyLength", p.bodyLength, 2.4f, 8, false);
    range("bodyWidth", p.bodyWidth, 1.2f, 2.6f, false);
    range("bodyHeight", p.bodyHeight, 0.9f, 4.2f, false);
    if (p.truckBody != 0 && p.truckBody != 1) bad += std::string(bad.empty() ? "" : "; ") + "truckBody must be 0 or 1";
    if (p.truckBody == 1 && (p.bodyLength < p.TruckWheelbase() + 1.9f || p.bodyHeight < 2.6f))
        bad += std::string(bad.empty() ? "" : "; ") + "a truckBody needs bodyLength over wheelbase + 1.9 and bodyHeight over 2.6";
    if (p.wheelbase != 0) range("wheelbase", p.wheelbase, p.truckBody == 1 ? 2.8f : 1.5f, 5, false);
    if (p.truckBody == 0 && p.wheelbase > 0 && p.bodyLength < p.wheelbase + 0.6f)
        bad += std::string(bad.empty() ? "" : "; ") + "bodyLength must be over wheelbase + 0.6";
    if (p.tankSide != 1 && p.tankSide != -1) bad += std::string(bad.empty() ? "" : "; ") + "tankSide must be 1 (left) or -1 (right)";
    range("engineZ", p.engineZ, 0.2f, 1.5f, false); range("headHeight", p.headHeight, 0.6f, 3.5f, false);
    range("manifoldWallMm", p.manifoldWallMm, 0, 20, false);
    range("exhaustWallDb", p.exhaustWallDb, -60, 40, false);
    range("hifi", p.hifi, 0, 1, false);
    range("stroke", p.stroke, 0.02f, 0.3f, false);
    range("conrod", p.conrod, 0, 1, false);
    range("compressionRatio", p.compressionRatio, 1, 40, true);
    range("pistonMass", p.pistonMass, 0, 10, false);
    range("dieselIdleFuel", p.dieselIdleFuel, 0, 1, false);
    range("idleRpm", p.idleRpm, 100, 20000, false);
    range("idleWander", p.idleWander, 0, 0.1f, false);
    range("idleUneven", p.idleUneven, 0, 1, false);
    range("idlePartialBurn", p.idlePartialBurn, 0, 1, false);
    range("idleBlockPa", p.idleBlockPa, 0, 100, false); range("idleValveNoise", p.idleValveNoise, 0, 2, false);
    range("limiterRpm", p.limiterRpm, p.idleRpm, 30000, true);
    range("burnDeg", p.burnDeg, 0, 720, true);
    range("wiebeA", p.wiebeA, 0, 100, true);
    range("wiebeM", p.wiebeM, -1, 20, true);
    range("wiebe2M", p.wiebe2M, -1, 20, true);
    range("wiebe2Deg", p.wiebe2Deg, 0, 720, false);
    range("wiebe2StartDeg", p.wiebe2StartDeg, -720, 720, false);
    range("intakeOpenDeg", p.intakeOpenDeg, 0, 720, true);
    range("exhaustOpenDeg", p.exhaustOpenDeg, 0, 720, true);
    if (p.intakeCloseDeg) range("duration from intakeCloseDeg", p.IntakeDuration(), 10, 720, false);
    if (p.exhaustCloseDeg) range("duration from exhaustCloseDeg", p.ExhaustDuration(), 10, 720, false);
    auto camLift = [&](const char* key, const std::vector<float>& points) {
        if (points.empty()) return;
        bool valid = points.size() >= 6 && points.size() % 2 == 0 && points.front() == 0 && points[1] == 0 &&
                     points[points.size() - 2] == 1 && points.back() == 0;
        for (size_t i = 2; valid && i + 1 < points.size() - 1; i += 2)
            valid = points[i] > points[i - 2] && points[i] < 1 && points[i + 1] > 0 && points[i + 1] <= 50;
        if (!valid)
            bad += std::string(bad.empty() ? "" : "; ") + key + " needs increasing fraction:lift-mm pairs from 0:0 to 1:0, with positive lift inside";
    };
    camLift("intakeCamLift", p.intakeCamLift);
    camLift("exhaustCamLift", p.exhaustCamLift);
    range("exhaustValveDiam", p.exhaustValveDiam, 0, 0.2f, false);
    range("intakeValveDiam", p.intakeValveDiam, 0, 0.2f, false);
    range("valveLift", p.valveLift, 0, 0.05f, false);
    range("valvesPerSide", p.valvesPerSide, 0, 8, false);
    if (p.intakeValveLift) range("intakeValveLift", *p.intakeValveLift, 0, 0.05f, false);
    if (p.exhaustValveLift) range("exhaustValveLift", *p.exhaustValveLift, 0, 0.05f, false);
    auto valveCount = [&](const char* key, const std::optional<float>& count) {
        if (!count) return;
        range(key, *count, 0, 8, false);
        if (std::floor(*count) != *count)
            bad += std::string(bad.empty() ? "" : "; ") + key + " must be a whole number";
    };
    valveCount("intakeValveCount", p.intakeValveCount);
    valveCount("exhaustValveCount", p.exhaustValveCount);
    range("cabinLength", p.cabinLength, 0, 20, true);
    range("cabinWidth", p.cabinWidth, 0, 20, true);
    range("cabinHeight", p.cabinHeight, 0, 20, true);
    range("cabinRT60", p.cabinRT60, 0, 10, true);
    range("outsideRT60", p.outsideRT60, 0, 30, true);
    range("afterfireOutletShare", p.afterfireOutletShare, 0, 1, false);
    range("afterfireDurationScale", p.afterfireDurationScale, 0.25f, 4, false);
    range("afterfireOutletDb", p.afterfireOutletDb, -40, 20, false);
    range("afterfireCrack", p.afterfireCrack, 0, 10, false);
    range("afterfireCrackHz", p.afterfireCrackHz, 50, 8000, false);
    range("afterfireCrackMs", p.afterfireCrackMs, 1, 200, false);
    range("replayDistanceScale", p.replayDistanceScale, 0.1f, 1.0f, false);
    range("replayTracksideDb", p.replayTracksideDb, -24, 24, false);
    range("outsideDistanceExp", p.outsideDistanceExp, 0.25f, 1.5f, false);
    range("fullScaleDb", p.fullScaleDb, 0, 250, false);
    range("cabinFullScaleDb", p.cabinFullScaleDb, 0, 250, false);
    range("simMass", p.simMass, 0, 1e5f, true);
    range("simEngineInertia", p.simEngineInertia, 0, 100, true);
    range("wheelRadius", p.wheelRadius, 0, 2, true);
    range("finalDriveRatio", p.finalDriveRatio, 0, 50, true);
    range("pinionTeeth", p.pinionTeeth, 0, 1000, true);
    list("gearTeeth", p.gearTeeth, 0, 1000, true);
    list("simGearRatios", p.simGearRatios, 0, 50, true);
    if (p.torqueRpm.size() != p.torqueCurve.size() ||
        std::adjacent_find(p.torqueRpm.begin(), p.torqueRpm.end(), std::greater_equal<float>()) != p.torqueRpm.end())
        bad += "; torqueRpm must be increasing and match torqueCurve in length";
    auto eq = [&](const char* key, const std::vector<float>& bands) {
        if (bands.size() % 2) bad += std::string("; ") + key + " needs frequency/gain pairs";
        for (size_t i = 0; i + 1 < bands.size(); i += 2) {
            range(key, bands[i], 0, 100000, true);
            range(key, bands[i + 1], -120, 120, false);
        }
    };
    eq("cabinEq", p.cabinEq);
    range("roadNoiseDb", p.roadNoiseDb, -200, 120, false);
    range("windNoiseDb", p.windNoiseDb, -200, 120, false);
    range("intakeSourceDb", p.intakeSourceDb, -200, 120, false);
    range("intakeRadiationDb", p.intakeRadiationDb, -200, 120, false);
    range("blockRadiationDb", p.blockRadiationDb, -200, 60, false);
    range("cabinModeDb", p.cabinModeDb, -200, 120, false);
    range("cabinLeakDb", p.cabinLeakDb, -200, 120, false);
    range("cabinExhaustDb", p.cabinExhaustDb, -24, 24, false);
    range("cabinJunctionNoise", p.cabinJunctionNoise, -1, 10, false);
    range("sourceExhaustGain", p.sourceExhaustGain, 0, 2, false);
    range("sourceIntakeGain", p.sourceIntakeGain, 0, 2, false);
    range("sourceTurboGain", p.sourceTurboGain, 0, 2, false);
    range("sourceBrakeGain", p.sourceBrakeGain, 0, 2, false);
    range("seed", p.seed, 0, 4294967040.0f, false);
    range("wiebe2Frac", p.wiebe2Frac, 0, 1, false);
    range("interiorMix", p.interiorMix, 0, 1, false);
    list("torqueRpm", p.torqueRpm, -1e5f, 1e5f, false);
    list("torqueCurve", p.torqueCurve, -100, 100, false);
    list("blockResHz", p.blockResHz, 0, 1e5f, true);
    for (const std::pair<const char*, const std::vector<float>*> v : {std::make_pair("firewallEntry", &p.firewallEntry),
             std::make_pair("floorEntry", &p.floorEntry), std::make_pair("tunnelEntry", &p.tunnelEntry),
             std::make_pair("backseatMic", &p.backseatMic), std::make_pair("bonnetMic", &p.bonnetMic), std::make_pair("bumperMic", &p.bumperMic)}) {
        if (!v.second->empty() && v.second->size() != 3) bad += std::string(bad.empty() ? "" : "; ") + v.first + ": " +
            std::to_string(v.second->size()) + " values (want x, y, z)";
        list(v.first, *v.second, -20, 20, false);
    }
    range("cabinEarlyShare", p.cabinEarlyShare, 0, 0.9f, false);
    range("bonnetVibration", p.bonnetVibration, 0, 100, false);
    range("bumperVibration", p.bumperVibration, 0, 100, false);
    range("mountWindDb", p.mountWindDb, -200, 40, false);
    range("outsideRoadDb", p.outsideRoadDb, -200, 40, false);
    range("turboRadiationDb", p.turboRadiationDb, -200, 40, false);
    range("ancillaryPa", p.ancillaryPa, 0, 1000, false);
    range("brakePa", p.brakePa, 0, 1000, false);
    range("brakeCabinPa", p.brakeCabinPa, 0, 1000, false);
    range("brakeSquealPa", p.brakeSquealPa, 0, 1000, false);
    range("brakeSquealHz", p.brakeSquealHz, 100, 20000, false);
    range("brakeSquealProb", p.brakeSquealProb, 0, 1, false);
    range("brakeGrooves", p.brakeGrooves, 0, 200, false);
    range("brakeBias", p.brakeBias, 0, 1, false);
    range("brakeWearKm", p.brakeWearKm, 0, 1e5f, false);
    range("brakeWear", p.brakeWear, 0, 1, false);
    range("brakeWhirr", p.brakeWhirr, 0, 100, false);
    range("outsideExhaustBrightDb", p.outsideExhaustBrightDb, 0, 24, false);
    range("outsideExhaustBrightHz", p.outsideExhaustBrightHz, 200, 20000, false);
    range("outsideExhaustRasp", p.outsideExhaustRasp, 0, 10, false);
    range("throttleAcoustic", p.throttleAcoustic, 0, 100, false);
    range("engineMass", p.engineMass, 0, 1000, false);
    range("blockAttenuationDb", p.blockAttenuationDb, 40, 200, false); range("bankAngle", p.bankAngle, 0, 180, false);
    range("crankInertia", p.crankInertia, 0, 100, false);
    range("turboMechEff", p.turboMechEff, 0, 1, true);
    range("turboMaxRpm", p.turboMaxRpm, 1000, 1e6f, false);
    range("turboBlades", p.turboBlades, 0, 64, false);
    range("turboHousingPa", p.turboHousingPa, 0, 1e4f, false);
    range("bypassPa", p.bypassPa, 0, 1e6f, false);
    range("surgePa", p.surgePa, 0, 1e4f, false);
    range("surgeHz", p.surgeHz, 0, 12000, false);
    range("alsSurge", p.alsSurge, 0, 1, false);
    range("wastegatePa", p.wastegatePa, 0, 1e4f, false);
    if (p.UseShaftTurbo()) range("turboInertia", p.turboInertia, 0, 1, true);
    else range("turboInertia", p.turboInertia, 0, 1, false);
    range("superchargerRatio", p.superchargerRatio, 0, 10, true);
    range("superchargerDisplacement", p.superchargerDisplacement, 0, 20, false);
    range("superchargerLobes", p.superchargerLobes, 2, 6, false);
    range("superchargerVolEff", p.superchargerVolEff, 0, 1.2f, true);
    range("superchargerLeakMm2", p.superchargerLeakMm2, 0, 1e4f, false);
    range("superchargerBypassMm2", p.superchargerBypassMm2, 0, 1e5f, false);
    range("superchargerMechEff", p.superchargerMechEff, 0, 1, true);
    range("superchargerGearTeeth", p.superchargerGearTeeth, 0, 500, false);
    range("superchargerPulseWidth", p.superchargerPulseWidth, 0.05f, 1, false);
    range("superchargerPulsation", p.superchargerPulsation, 0, 100, false);
    range("superchargerInletRipple", p.superchargerInletRipple, 0, 1, false);
    range("superchargerHousingPa", p.superchargerHousingPa, 0, 1e4f, false);
    range("superchargerGearPa", p.superchargerGearPa, 0, 1e4f, false);
    if (p.supercharger && p.turbo) bad += std::string(bad.empty() ? "" : "; ") + "supercharger and turbo together (twincharging is not modelled)";
    if (p.supercharger && !(p.superchargerDisplacement > 0)) bad += std::string(bad.empty() ? "" : "; ") + "supercharger = 1 needs superchargerDisplacement";
    if (p.supercharger && !(p.boostPressure > 1)) bad += std::string(bad.empty() ? "" : "; ") + "supercharger = 1 needs boostPressure (bar absolute, > 1)";
    if (bad.empty()) return true;
    err = "preset: " + bad;
    return false;
}

bool ValidatePreset(const Preset& p, std::string& err)
{
    return ValidatePreset(p, err, nullptr);
}

static bool ParsePreset(std::istream& f, Preset& result, std::string& err,
                        const std::vector<std::string>& overrides, std::vector<PresetField>* fields = nullptr)
{
    Preset p = result;
    using Setter = std::function<void(const std::string&)>;
    std::map<std::string, Setter> keys;
    bool numOk = true;   // the setters clear it on a value that isn't a whole, finite number
    auto number = [](float value) {
        char buffer[32];
        const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
        return std::string(buffer, result.ptr);
    };
    auto F = [&](const char* k, float& dst) {
        if (fields) fields->push_back({k, number(dst), PresetField::Number});
        keys[Lower(k)] = [&dst, &numOk](const std::string& v) { if (!ParseFloat(v, dst)) numOk = false; };
    };
    auto optionalFloat = [&](const char* k, std::optional<float>& dst) {
        if (fields) fields->push_back({k, dst ? number(*dst) : "", PresetField::Number});
        keys[Lower(k)] = [&dst, &numOk](const std::string& v) {
            float value = 0;
            if (ParseFloat(v, value)) dst = value;
            else numOk = false;
        };
    };
    auto B = [&](const char* k, bool& dst) {
        if (fields) fields->push_back({k, dst ? "1" : "0", PresetField::Toggle});
        keys[Lower(k)] = [&dst, &numOk](const std::string& v) {
            const auto value = Lower(v);
            if (value == "1" || value == "true" || value == "on" || value == "yes") dst = true;
            else if (value == "0" || value == "false" || value == "off" || value == "no") dst = false;
            else numOk = false;
        };
    };
    auto L = [&](const char* k, std::vector<float>& dst) {
        if (fields) {
            std::string value;
            for (float v : dst) {
                if (!value.empty()) value += ", ";
                value += number(v);
            }
            fields->push_back({k, std::move(value), PresetField::Text});
        }
        keys[Lower(k)] = [&dst, &numOk](const std::string& v) { dst = FloatList(v, numOk); };
    };

    keys["name"] = [&](const std::string& v) { p.name = v; };
    keys["rsfcarids"] = [&](const std::string& v) {
        p.rsfCarIds.clear();
        std::istringstream ids(v);
        std::string item;
        while (std::getline(ids, item, ',')) {
            item = Trim(item);
            if (item.empty()) continue;
            char* end = nullptr;
            const double id = std::strtod(item.c_str(), &end);
            if (*end || !(id >= 0 && id <= INT_MAX) || std::trunc(id) != id) { numOk = false; break; }
            p.rsfCarIds.push_back(static_cast<int>(id));
        }
    };

    L("firingAngles", p.firingAngles); L("firingOrder", p.firingOrder); L("firingIntervals", p.firingIntervals);
    L("cylinderTrim", p.cylinderTrim);
    F("idleRpm", p.idleRpm); F("limiterRpm", p.limiterRpm); F("limiterBand", p.limiterBand); F("limiterCutProb", p.limiterCutProb);
    F("evoDeg", p.evoDeg); F("exhaustOpenDeg", p.exhaustOpenDeg);

    F("cycleVariance", p.cycleVariance); F("idleVariance", p.idleVariance);
    F("idleWander", p.idleWander); F("idleUneven", p.idleUneven); F("idlePartialBurn", p.idlePartialBurn); F("idleBlockPa", p.idleBlockPa); F("idleValveNoise", p.idleValveNoise);
    F("combustionJitterDeg", p.combustionJitterDeg); F("burnVariance", p.burnVariance); F("crankRipple", p.crankRipple);

    F("whineJitter", p.whineJitter); F("whineNoise", p.whineNoise);
    L("torqueRpm", p.torqueRpm); L("torqueCurve", p.torqueCurve);

    B("turbo", p.turbo); F("spoolStartRpm", p.spoolStartRpm); F("spoolFullRpm", p.spoolFullRpm);
    F("spoolUpTime", p.spoolUpTime); F("spoolDownTime", p.spoolDownTime);
    F("whistleMinHz", p.whistleMinHz); F("whistleMaxHz", p.whistleMaxHz);

    B("als", p.als); F("alsThrottle", p.alsThrottle); F("alsMinRpm", p.alsMinRpm); F("alsMaxTime", p.alsMaxTime);
    F("alsSpool", p.alsSpool); F("alsBangProb", p.alsBangProb); F("alsPopProb", p.alsPopProb);
    F("alsPopHeat", p.alsPopHeat); F("alsPopMs", p.alsPopMs);
    F("afterfireOutletShare", p.afterfireOutletShare);
    F("afterfireDurationScale", p.afterfireDurationScale);
    F("afterfireOutletDb", p.afterfireOutletDb); F("afterfireCrack", p.afterfireCrack);
    F("afterfireCrackHz", p.afterfireCrackHz); F("afterfireCrackMs", p.afterfireCrackMs);
    F("alsCutProb", p.alsCutProb);
    F("crackleRate", p.crackleRate); F("crackleGain", p.crackleGain);
    B("flatShift", p.flatShift); F("shiftCutMs", p.shiftCutMs); F("cutBangProb", p.cutBangProb); F("overrunPopProb", p.overrunPopProb);

    L("blockResHz", p.blockResHz);
    L("gearTeeth", p.gearTeeth); F("reverseTeeth", p.reverseTeeth); F("finalDriveRatio", p.finalDriveRatio);
    F("pinionTeeth", p.pinionTeeth); F("wheelRadius", p.wheelRadius); F("whineGain", p.whineGain);
    F("whineOverrun", p.whineOverrun); F("finalWhineGain", p.finalWhineGain); F("clunkGain", p.clunkGain); F("rattleGain", p.rattleGain);
    F("gearboxPa", p.gearboxPa); F("gearboxCabinPa", p.gearboxCabinPa);
    F("brakePa", p.brakePa); F("brakeCabinPa", p.brakeCabinPa); F("brakeSquealPa", p.brakeSquealPa);
    F("brakeSquealHz", p.brakeSquealHz); F("brakeSquealProb", p.brakeSquealProb); F("brakeGrooves", p.brakeGrooves);
    F("brakeBias", p.brakeBias); F("brakeWearKm", p.brakeWearKm); F("brakeWear", p.brakeWear); F("brakeWhirr", p.brakeWhirr);

    F("interiorMix", p.interiorMix);
    F("sourceExhaustGain", p.sourceExhaustGain); F("sourceIntakeGain", p.sourceIntakeGain);
    F("sourceTurboGain", p.sourceTurboGain); F("sourceBrakeGain", p.sourceBrakeGain);

    // "63:+2, 125:0, 250:-3" -> flat list of pairs
    auto pairList = [&numOk](const std::string& v) {
        std::vector<float> out;
        std::stringstream ss(v);
        std::string item;
        while (std::getline(ss, item, ',')) {
            size_t c = item.find(':');
            if (c == std::string::npos) { if (!Trim(item).empty()) numOk = false; continue; }
            float x, y;
            if (!ParseFloat(item.substr(0, c), x) || !ParseFloat(item.substr(c + 1), y)) { numOk = false; continue; }
            out.push_back(x);
            out.push_back(y);
        }
        return out;
    };
    keys["cabineq"] = [&](const std::string& v) { p.cabinEq = pairList(v); };


    F("finalWhine2Ratio", p.finalWhine2Ratio); F("finalWhine2Gain", p.finalWhine2Gain);

    F("bore", p.bore); F("stroke", p.stroke); F("conrod", p.conrod); F("compressionRatio", p.compressionRatio); F("pistonMass", p.pistonMass);
    F("ignitionDeg", p.ignitionDeg); F("alsIgnitionDeg", p.alsIgnitionDeg); F("burnDeg", p.burnDeg);
    F("wiebeA", p.wiebeA); F("wiebeM", p.wiebeM); F("wiebe2Frac", p.wiebe2Frac); F("wiebe2StartDeg", p.wiebe2StartDeg);
    F("wiebe2Deg", p.wiebe2Deg); F("wiebe2M", p.wiebe2M);
    F("frictionMep", p.frictionMep);
    F("ivoDeg", p.ivoDeg); F("intakeOpenDeg", p.intakeOpenDeg);
    F("exhaustValveDiam", p.exhaustValveDiam); F("intakeValveDiam", p.intakeValveDiam);
    F("valveLift", p.valveLift); F("valvesPerSide", p.valvesPerSide); F("boostPressure", p.boostPressure);
    optionalFloat("intakeValveLift", p.intakeValveLift); optionalFloat("exhaustValveLift", p.exhaustValveLift);
    optionalFloat("intakeValveCount", p.intakeValveCount); optionalFloat("exhaustValveCount", p.exhaustValveCount);
    optionalFloat("intakeCloseDeg", p.intakeCloseDeg); optionalFloat("exhaustCloseDeg", p.exhaustCloseDeg);
    keys["intakecamlift"] = [&](const std::string& v) { p.intakeCamLift = pairList(v); };
    keys["exhaustcamlift"] = [&](const std::string& v) { p.exhaustCamLift = pairList(v); };
    F("closedThrottleMap", p.closedThrottleMap); F("dieselIdleFuel", p.dieselIdleFuel);

    F("wallLoss", p.wallLoss); F("nonlinearity", p.nonlinearity);
    keys["bendloss"] = [&](const std::string& v) { numOk = ParseFloat(v, p.bendLoss); p.bendLossSet = true; };
    F("shape", p.shape); F("bodyLength", p.bodyLength); F("bodyWidth", p.bodyWidth); F("bodyHeight", p.bodyHeight); F("truckBody", p.truckBody); F("wheelbase", p.wheelbase); F("tankSide", p.tankSide); F("exhaustWallMm", p.exhaustWallMm); F("manifoldWallMm", p.manifoldWallMm); F("exhaustWallDb", p.exhaustWallDb);
    F("hifi", p.hifi);

    F("engineX", p.engineX); F("gearboxX", p.gearboxX); F("engineZ", p.engineZ); F("headHeight", p.headHeight);
    F("driverY", p.driverY); F("cameraDistance", p.cameraDistance); F("cameraHeight", p.cameraHeight);
    F("groundReflection", p.groundReflection); F("cabinReflections", p.cabinReflections); F("cabinRT60", p.cabinRT60);
    F("outsideReverbM", p.outsideReverbM); F("outsideFieldDecay", p.outsideFieldDecay); F("outsideRT60", p.outsideRT60); F("outsideReverbHz", p.outsideReverbHz);
    F("stereoWidth", p.stereoWidth); F("cabinLength", p.cabinLength); F("cabinWidth", p.cabinWidth); F("cabinHeight", p.cabinHeight);

    F("replayDistanceScale", p.replayDistanceScale);
    F("replayTracksideDb", p.replayTracksideDb);
    F("outsideDistanceExp", p.outsideDistanceExp);
    F("tailDirection", p.tailDirection); F("seed", p.seed);

    F("octane", p.octane); F("throttleJetK", p.throttleJetK); F("junctionNoise", p.junctionNoise); F("cabinJunctionNoise", p.cabinJunctionNoise); F("burnEfficiency", p.burnEfficiency); F("heatTransfer", p.heatTransfer); F("wallTempK", p.wallTempK); B("portComposition", p.portComposition); F("portMixCycles", p.portMixCycles);
    F("whistlePa", p.whistlePa); F("restrictorMm", p.restrictorMm); F("fullScaleDb", p.fullScaleDb); F("jetNoise", p.jetNoise); F("outsideLowpassHz", p.outsideLowpassHz); F("outsideLowpassFarHz", p.outsideLowpassFarHz); F("outsideLowpassFarM", p.outsideLowpassFarM); F("intakeSourceDb", p.intakeSourceDb); F("intakeRadiationDb", p.intakeRadiationDb); F("turboRadiationDb", p.turboRadiationDb); F("blockRadiationDb", p.blockRadiationDb); F("valvetrainPa", p.valvetrainPa);

    keys["roadsurface"] = [&](const std::string& v) {
        const auto value = Lower(v);
        if (value == "gravel") p.roadSurface = 1;
        else if (value == "tarmac") p.roadSurface = 0;
        else numOk = false;
    };
    F("roadNoiseDb", p.roadNoiseDb); F("windNoiseDb", p.windNoiseDb); F("outsideRoadDb", p.outsideRoadDb);
    F("outsideExhaustBrightDb", p.outsideExhaustBrightDb); F("outsideExhaustBrightHz", p.outsideExhaustBrightHz);
    F("outsideExhaustRasp", p.outsideExhaustRasp);
    F("panelMass", p.panelMass); F("cabinLeakDb", p.cabinLeakDb); F("engineMass", p.engineMass); F("blockAttenuationDb", p.blockAttenuationDb); F("bankAngle", p.bankAngle);
    F("structurePa", p.structurePa); F("panelHz", p.panelHz); F("rocking1Pa", p.rocking1Pa); F("rocking2Pa", p.rocking2Pa); F("rockingRpm", p.rockingRpm);
    F("cabinModeHz", p.cabinModeHz); F("cabinModeDb", p.cabinModeDb); F("cabinModeQ", p.cabinModeQ);
    F("cabinFullScaleDb", p.cabinFullScaleDb);
    F("cabinExhaustDb", p.cabinExhaustDb);

    F("meanFlow", p.meanFlow);

    F("launchRpm", p.launchRpm);
    F("fanGain", p.fanGain); F("fanOnC", p.fanOnC); F("fanOffC", p.fanOffC); F("fanX", p.fanX);
    F("diffFanGain", p.diffFanGain); F("diffFanOnC", p.diffFanOnC); F("diffFanOffC", p.diffFanOffC);
    F("diffFanX", p.diffFanX); F("diffFanY", p.diffFanY);
    F("fuelPumpGain", p.fuelPumpGain); F("fuelPumpX", p.fuelPumpX); F("fuelPumpY", p.fuelPumpY);

    L("firewallEntry", p.firewallEntry); L("floorEntry", p.floorEntry); L("tunnelEntry", p.tunnelEntry);
    L("backseatMic", p.backseatMic); L("bonnetMic", p.bonnetMic); L("bumperMic", p.bumperMic);
    F("cabinEarlyShare", p.cabinEarlyShare); F("bonnetVibration", p.bonnetVibration); F("bumperVibration", p.bumperVibration);
    F("mountWindDb", p.mountWindDb);
    F("ancillaryPa", p.ancillaryPa); F("throttleAcoustic", p.throttleAcoustic);
    B("physicalVariation", p.physicalVariation); F("crankInertia", p.crankInertia); B("gearTorque", p.gearTorque);
    keys["turbomodel"] = [&](const std::string& v) {
        std::string s = Lower(v);
        if (s == "auto") p.turboModel = -1;
        else if (s == "map") p.turboModel = 0;
        else if (s == "shaft") p.turboModel = 1;
        else numOk = false;
    };
    F("turboInertia", p.turboInertia); F("turboBlades", p.turboBlades); F("turboMechEff", p.turboMechEff);
    F("turboMaxRpm", p.turboMaxRpm); F("turboHousingPa", p.turboHousingPa); F("bypassPa", p.bypassPa); F("surgePa", p.surgePa); F("surgeHz", p.surgeHz); F("alsSurge", p.alsSurge); F("wastegatePa", p.wastegatePa);
    keys["exhaustmaterial"] = [&](const std::string& v) { p.exhaustMaterial = Lower(v); };
    keys["manifoldmaterial"] = [&](const std::string& v) { p.manifoldMaterial = Lower(v); };
    keys["wastegateoutlet"] = [&](const std::string& v) { p.wastegateOutlet = Lower(v); };
    F("turboX", p.turboX); F("turboY", p.turboY); F("turboZ", p.turboZ);
    B("supercharger", p.supercharger); F("superchargerRatio", p.superchargerRatio);
    F("superchargerDisplacement", p.superchargerDisplacement); F("superchargerLobes", p.superchargerLobes);
    F("superchargerVolEff", p.superchargerVolEff); F("superchargerLeakMm2", p.superchargerLeakMm2); F("superchargerBypassMm2", p.superchargerBypassMm2);
    F("superchargerMechEff", p.superchargerMechEff); F("superchargerGearTeeth", p.superchargerGearTeeth);
    F("superchargerPulseWidth", p.superchargerPulseWidth); F("superchargerPulsation", p.superchargerPulsation); F("superchargerInletRipple", p.superchargerInletRipple);
    F("superchargerHousingPa", p.superchargerHousingPa); F("superchargerGearPa", p.superchargerGearPa);
    keys["afterfire"] = [&](const std::string& v) {
        std::string s = Lower(v);
        if (s == "legacy") p.afterfireModel = 0; else if (s == "inventory") p.afterfireModel = 1; else numOk = false;
    };

    F("simMaxTorque", p.simMaxTorque); F("simMass", p.simMass); F("simEngineInertia", p.simEngineInertia);
    L("simGearRatios", p.simGearRatios); F("simReverseRatio", p.simReverseRatio);

    if (fields) {
        fields->push_back({"bendLoss", number(p.bendLoss), PresetField::Number});
        for (const auto& entry : keys) {
            if (std::none_of(fields->begin(), fields->end(), [&](const PresetField& field) { return Lower(field.key) == entry.first; }))
                fields->push_back({entry.first, {}, PresetField::Text});
        }
        return ValidatePreset(p, err, fields);
    }

    std::string line, warnings, section, errors;
    auto apply = [&](std::string line, const std::string& where) {
        size_t c = line.find_first_of(";#");
        if (c != std::string::npos) line = line.substr(0, c);
        line = Trim(line);
        if (line.empty()) return;
        if (line[0] == '[') {
            size_t e = line.find(']');
            section = Lower(Trim(line.substr(1, e == std::string::npos ? std::string::npos : e - 1)));
            return;
        }
        if (section.rfind("network.", 0) == 0 || section.rfind("turbo.", 0) == 0 ||
            section.rfind("voicing.", 0) == 0 || section.rfind("geometry.", 0) == 0) {
            p.network.emplace_back(section, line);
            return;
        }
        size_t eq = line.find('=');
        if (eq == std::string::npos) return;
        std::string k = Lower(Trim(line.substr(0, eq)));
        std::string v = Trim(line.substr(eq + 1));
        auto it = keys.find(k);
        if (it != keys.end()) {
            numOk = true;
            it->second(v);
            if (!numOk) errors += where + ": " + k + " = '" + v + "' is not a (finite) number\n";
        } else {
            warnings += where + ": unknown key '" + k + "'\n";
        }
    };
    int lineNo = 0;
    while (std::getline(f, line)) {
        if (++lineNo == 1 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
        apply(line, "line " + std::to_string(lineNo));
    }
    section.clear();   // overrides are plain keys, whatever section the file ended in
    for (const std::string& o : overrides) apply(o, "override");
    if (!errors.empty()) { err = errors; return false; }

    NormalizePreset(p);
    if (!ValidatePreset(p, err)) return false;

    result = std::move(p);
    err = warnings;
    return true;
}

bool LoadPreset(const std::wstring& path, Preset& result, std::string& err, const std::vector<std::string>& overrides)
{
    std::ifstream file{std::filesystem::path(path)};
    if (!file) {
        err = "cannot open preset file";
        return false;
    }
    return ParsePreset(file, result, err, overrides);
}

bool LoadPresetText(const std::string& text, Preset& result, std::string& err)
{
    std::istringstream input(text);
    return ParsePreset(input, result, err, {});
}

std::vector<PresetField> PresetFields()
{
    std::istringstream input;
    Preset preset;
    std::string err;
    std::vector<PresetField> fields;
    ParsePreset(input, preset, err, {}, &fields);
    return fields;
}

}
