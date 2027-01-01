#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace es {

// samples: interleaved when channels > 1.
inline bool WriteWav16(const std::wstring& path, const std::vector<float>& samples, int sampleRate, int channels = 2)
{
    if (channels <= 0 || channels > UINT16_MAX / 2 || sampleRate <= 0 ||
        uint64_t(sampleRate) * channels * 2 > UINT32_MAX ||
        samples.size() % channels || samples.size() > (UINT32_MAX - 36u) / 2u) return false;
    FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"wb") != 0 || !f) return false;
    uint32_t dataBytes = (uint32_t)samples.size() * 2;
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16((uint16_t)channels); u32(sampleRate);
    u32(uint32_t(sampleRate) * channels * 2); u16((uint16_t)(channels * 2)); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    for (float s : samples) {
        float c = !std::isfinite(s) ? 0.0f : s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s);
        int16_t v = (int16_t)std::lround(c * 32767.0f);
        fwrite(&v, 2, 1, f);
    }
    const bool written = !std::ferror(f);
    return std::fclose(f) == 0 && written;
}

// 32-bit float WAV (format 3): no clamping, for diagnostic stems that may exceed full scale.
inline bool WriteWavFloat(const std::wstring& path, const std::vector<float>& samples, int sampleRate, int channels = 2)
{
    if (channels <= 0 || channels > UINT16_MAX / 4 || sampleRate <= 0 ||
        uint64_t(sampleRate) * channels * 4 > UINT32_MAX ||
        samples.size() % channels || samples.size() > (UINT32_MAX - 50u) / 4u) return false;
    FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"wb") != 0 || !f) return false;
    uint32_t dataBytes = (uint32_t)samples.size() * 4;
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(4 + 26 + 12 + 8 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(18); u16(3); u16((uint16_t)channels); u32(sampleRate);
    u32(uint32_t(sampleRate) * channels * 4); u16((uint16_t)(channels * 4)); u16(32); u16(0);
    fwrite("fact", 1, 4, f); u32(4); u32((uint32_t)(samples.size() / std::max(channels, 1)));
    fwrite("data", 1, 4, f); u32(dataBytes);
    fwrite(samples.data(), 4, samples.size(), f);
    const bool written = !std::ferror(f);
    return std::fclose(f) == 0 && written;
}

}
