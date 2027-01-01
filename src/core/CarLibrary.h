// Maps the car slot reported by telemetry to an RSF car id (via Cars\Cars.ini) and then to a preset.
#pragma once
#include "Preset.h"

#include <string>
#include <vector>

namespace es {

struct PresetEntry {
    std::wstring path;
    Preset preset;
};

class CarLibrary {
public:
    void loadPresets(const std::wstring& folder);       // every *.ini in folder
    void setCarsIni(const std::wstring& carsIniPath) { carsIni_ = carsIniPath; }

    // Returns nullptr when no preset is registered for the car in that slot.
    const PresetEntry* findForSlot(int slot, int* rsfIdOut = nullptr, std::string* carNameOut = nullptr) const;

    // Re-reads one preset file in place (pointers into presets() stay valid). On failure the old entry is
    // kept and nullptr returned; err holds errors and warnings either way.
    const PresetEntry* reloadPreset(const std::wstring& path, std::string& err);

    const std::vector<PresetEntry>& presets() const { return presets_; }
    const std::string& log() const { return log_; }

private:
    std::vector<PresetEntry> presets_;
    std::wstring carsIni_;
    std::string log_;
};

std::string Narrow(const std::wstring& w);

}
