#pragma once

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <string>
#include <vector>
#include "../../core/Preset.h"

namespace editor {

enum class Action { Open, Preview, Save, Reload };

struct Document {
    std::wstring path;
    std::string text;
};

struct Request {
    Action action;
    Document saved;
    std::string draft;
};

struct Reply {
    std::wstring message;
    std::optional<Document> saved;
};

inline bool Read(const std::wstring& path, std::string& text)
{
    std::ifstream file(std::filesystem::path(path), std::ios::binary);
    if (!file) return false;
    text.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    return !file.bad() && text.find('\0') == std::string::npos;
}

// Keep the target intact if the write fails. The temporary file lives on the same volume.
inline bool Save(const Document& original, const std::string& text)
{
    const auto directory = std::filesystem::path(original.path).parent_path();
    wchar_t temp[MAX_PATH];
    if (!GetTempFileNameW(directory.c_str(), L"ess", 0, temp)) return false;
    bool written = false;
    {
        std::ofstream file(std::filesystem::path(temp), std::ios::binary | std::ios::trunc);
        file.write(text.data(), text.size());
        file.close();
        written = !!file;
    }
    std::string actual;
    if (written && Read(original.path, actual) && actual == original.text &&
        ReplaceFileW(original.path.c_str(), temp, nullptr, 0, nullptr, nullptr))
        return true;
    DeleteFileW(temp);
    return false;
}

inline std::string Lower(std::string text)
{
    for (char& ch : text)
        if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    return text;
}

inline std::optional<float> Number(const std::string& value)
{
    char* end = nullptr;
    const float number = std::strtof(value.c_str(), &end);
    if (end == value.c_str() || *end || !std::isfinite(number)) return {};
    return number;
}

inline std::string NumberText(float value)
{
    char buffer[32];
    const auto formatted = std::to_chars(buffer, buffer + sizeof(buffer), value);
    return std::string(buffer, formatted.ptr);
}

struct Parameter {
    std::string section, key, initial, value;
    size_t start = std::string::npos, end = 0;
    es::PresetField::Kind kind = es::PresetField::Text;
    std::optional<std::pair<float, float>> limits;
    float low = 0, high = 1;

    void SetSliderRange(float center)
    {
        const double span = center == 0 ? 1.0 : std::max(std::abs(double(center)), 1e-8);
        const double bound = std::numeric_limits<float>::max();
        low = (float)std::max(-bound, center - span);
        high = (float)std::min(bound, center + span);
        if (limits) {
            low = std::min(center, std::max(low, limits->first));
            high = std::max(center, std::min(high, limits->second));
        }
    }

    bool Changed() const { return value != initial; }
};

inline std::vector<Parameter> Parameters(const std::string& text)
{
    static const auto fields = es::PresetFields();
    const auto trim = [&](size_t& start, size_t& end) {
        while (start < end && (text[start] == ' ' || text[start] == '\t' || text[start] == '\r')) ++start;
        while (end > start && (text[end - 1] == ' ' || text[end - 1] == '\t' || text[end - 1] == '\r')) --end;
    };
    std::vector<Parameter> rows;
    std::string section = "General";
    bool raw = false;
    size_t offset = text.compare(0, 3, "\xEF\xBB\xBF") == 0 ? 3 : 0;
    while (offset < text.size()) {
        size_t start = offset, end = std::min(text.find('\n', offset), text.size());
        offset = end + 1;
        end = std::min(end, text.find_first_of(";#", start));
        trim(start, end);
        if (start == end) continue;
        if (text[start] == '[') {
            const size_t close = text.find(']', start + 1);
            section = text.substr(start + 1, std::min(end, close) - start - 1);
            const auto group = Lower(section);
            raw = group.rfind("network.", 0) == 0 || group.rfind("turbo.", 0) == 0 ||
                  group.rfind("voicing.", 0) == 0 || group.rfind("geometry.", 0) == 0;
            continue;
        }
        const size_t equals = text.find('=', start);
        if (equals >= end) {
            if (raw) {
                const auto value = text.substr(start, end - start);
                rows.push_back({section, "Row " + std::to_string(rows.size() + 1), value, value, start, end});
            }
            continue;
        }
        size_t keyEnd = equals;
        trim(start, keyEnd);
        const auto key = text.substr(start, keyEnd - start);
        const auto lower = Lower(key);
        size_t valueStart = equals + 1;
        trim(valueStart, end);
        const auto value = text.substr(valueStart, end - valueStart);
        Parameter row{section, key, value, value, valueStart, end};
        const auto match = std::find_if(fields.begin(), fields.end(), [&](const es::PresetField& field) { return Lower(field.key) == lower; });
        if (!raw && match != fields.end()) {
            row.kind = match->kind;
            row.limits = match->limits;
        } else if (Number(value)) row.kind = es::PresetField::Number;
        row.SetSliderRange(Number(value).value_or(0.0f));
        rows.push_back(std::move(row));
    }
    for (const auto& field : fields) {
        const auto lower = Lower(field.key);
        if (std::any_of(rows.begin(), rows.end(), [&](const Parameter& row) { return Lower(row.key) == lower; }))
            continue;
        Parameter row{"Unset parameters", field.key, field.value, field.value, std::string::npos, 0, field.kind, field.limits};
        row.SetSliderRange(Number(row.value).value_or(0.0f));
        rows.push_back(std::move(row));
    }
    return rows;
}

inline std::string Draft(const std::string& saved, const std::vector<Parameter>& rows)
{
    std::string draft;
    size_t copied = 0;
    for (const auto& row : rows) {
        if (!row.Changed() || row.start == std::string::npos) continue;
        draft.append(saved, copied, row.start - copied);
        draft += row.value;
        copied = row.end;
    }
    draft.append(saved, copied, std::string::npos);
    const char* newline = saved.find("\r\n") == std::string::npos ? "\n" : "\r\n";
    bool added = false;
    for (const auto& row : rows) {
        if (!row.Changed() || row.start != std::string::npos) continue;
        if (!added) {
            draft += newline;
            draft += "[parameters]";
            draft += newline;
            added = true;
        }
        draft += row.key + " = " + row.value + newline;
    }
    return draft;
}

}
