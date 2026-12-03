#pragma once

// Phase wrapping and looped Catmull-Rom of motion lanes (private to tanh::Modulation).

#include <tanh/core/AbiNamespace.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace thl::inline THL_ABI_NAMESPACE::modulation::detail {

/// Wrap @p value into [0, length). Returns 0 for length <= 0 or a non-finite value.
[[nodiscard]] inline double wrap_phase(double value, double length) {
    if (!(length > 0.0) || !std::isfinite(value)) { return 0.0; }
    double p = value - (std::floor(value / length) * length);
    if (p >= length || p < 0.0) { p = 0.0; }
    return p;
}

/// Uniform Catmull-Rom through @p n looping points at the fractional @p index,
/// clamped to [0, 1]. Returns 0 for n == 0.
[[nodiscard]] float catmull_rom_wrap(const float* points, size_t n, double index);

/// Catmull-Rom without wrapping across the ends (LoopEnd::Jump).
[[nodiscard]] float catmull_rom_clamped(const float* points, size_t n, double index);

/// Straight line through the points. Smoothing 0 plays this: a pause stays put, a step is not
/// pulled toward the next stroke.
[[nodiscard]] inline float lerp_wrap(const float* points, size_t n, double index) {
    if (n == 0 || points == nullptr) { return 0.0f; }
    const double idx = wrap_phase(index, static_cast<double>(n));
    auto i0 = static_cast<size_t>(idx);
    if (i0 >= n) { i0 = n - 1; }
    const float u = static_cast<float>(idx - static_cast<double>(i0));
    const size_t i1 = i0 + 1 >= n ? 0 : i0 + 1;
    return points[i0] + ((points[i1] - points[i0]) * u);
}

[[nodiscard]] inline float lerp_clamped(const float* points, size_t n, double index) {
    if (n == 0 || points == nullptr) { return 0.0f; }
    if (n == 1) { return points[0]; }
    const double last = static_cast<double>(n - 1);
    const double idx = std::clamp(index, 0.0, last);
    const auto i0 = static_cast<size_t>(idx);
    const float u = static_cast<float>(idx - static_cast<double>(i0));
    const size_t i1 = i0 + 1 < n ? i0 + 1 : i0;
    return points[i0] + ((points[i1] - points[i0]) * u);
}

}  // namespace thl::inline THL_ABI_NAMESPACE::modulation::detail
