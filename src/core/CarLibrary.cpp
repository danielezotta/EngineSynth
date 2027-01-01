#include "CarLibrary.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <algorithm>

namespace es {

std::string Narrow(const std::wstring& w)
{
    if (w.empty()) return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), &s[0], n, nullptr, nullptr);
    return s;
}

void CarLibrary::loadPresets(const std::wstring& folder)
{
    presets_.clear();
    log_.clear();
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW((folder + L"\\*.ini").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) {
        log_ = "no presets found in " + Narrow(folder) + "\n";
        return;
    }
    do {
        PresetEntry e;
        e.path = folder + L"\\" + fd.cFileName;
        std::string err;
        if (LoadPreset(e.path, e.preset, err)) presets_.push_back(std::move(e));
        if (!err.empty()) log_ += Narrow(fd.cFileName) + ": " + err;
    } while (FindNextFileW(h, &fd));
    FindClose(h);
    std::sort(presets_.begin(), presets_.end(), [](const PresetEntry& a, const PresetEntry& b) { return a.preset.name < b.preset.name; });
}

const PresetEntry* CarLibrary::reloadPreset(const std::wstring& path, std::string& err)
{
    for (PresetEntry& e : presets_) {
        if (e.path != path) continue;
        Preset p;
        if (!LoadPreset(path, p, err)) return nullptr;
        e.preset = std::move(p);
        return &e;
    }
    err = "not a loaded preset\n";
    return nullptr;
}

const PresetEntry* CarLibrary::findForSlot(int slot, int* rsfIdOut, std::string* carNameOut) const
{
    if (slot < 0 || carsIni_.empty()) return nullptr;
    wchar_t section[16];
    swprintf_s(section, L"Car%02d", slot);
    int rsfId = GetPrivateProfileIntW(section, L"RSFCarID", -1, carsIni_.c_str());
    if (rsfIdOut) *rsfIdOut = rsfId;
    if (carNameOut) {
        wchar_t name[128] = {};
        GetPrivateProfileStringW(section, L"CarName", L"", name, 128, carsIni_.c_str());
        *carNameOut = Narrow(name);
    }
    if (rsfId < 0) return nullptr;
    for (const PresetEntry& e : presets_)
        for (int id : e.preset.rsfCarIds)
            if (id == rsfId) return &e;
    return nullptr;
}

}
