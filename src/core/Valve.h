#pragma once
#include <cmath>
#include <vector>

namespace es {

// Called while building the crank-angle tables. The preset loader checks the sample order and endpoints.
inline float CamLiftAt(float fraction, float peak, const std::vector<float>& samples)
{
    if (samples.empty()) return peak * std::pow(std::sin(3.14159265358979323846f * fraction), 0.8f);
    for (size_t i = 2; i < samples.size(); i += 2) {
        if (fraction <= samples[i]) {
            const float t = (fraction - samples[i - 2]) / (samples[i] - samples[i - 2]);
            return 0.001f * (samples[i - 1] + t * (samples[i + 1] - samples[i - 1]));
        }
    }
    return 0;
}

}
