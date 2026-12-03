#include "tanh/modulation/detail/MotionTakeRecorder.h"

#include <tanh/core/AbiNamespace.h>
#include <tanh/modulation/MotionLane.h>
#include <tanh/modulation/MotionTypes.h>
#include <tanh/utils/RealtimeSanitizer.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "MotionInterpolation.h"
#include "MotionSeam.h"

namespace thl::inline THL_ABI_NAMESPACE::modulation::detail {

namespace {

constexpr size_t k_min_capacity = 16;
constexpr size_t k_free_bars = 16;
constexpr double k_tick_eps = 1e-9;
// A free take counts as still while its channels stay within this distance (the sum of the
// channels' |d|) of its first or last point: finger jitter, no move.
constexpr double k_still_distance = 0.002;

// Nearest of 1/4, 1/2, 1, 2, 4, 8, 16 bars by ratio (log2), so the stretch is the smallest.
double snap_bars(double bars) {
    if (!(bars > 0.0)) { return 1.0; }
    return std::exp2(std::clamp(std::round(std::log2(bars)), -2.0, 4.0));
}

}  // namespace

void MotionTakeRecorder::prepare(const MotionRecorderConfig& config, size_t num_channels) {
    m_config = config;
    m_config.m_max_points = std::max(m_config.m_max_points, k_min_capacity);
    m_config.m_min_tpb = std::max<uint32_t>(m_config.m_min_tpb, 1);
    m_config.m_max_tpb = std::max(m_config.m_max_tpb, m_config.m_min_tpb);
    if (!(m_config.m_rate > 0.0)) { m_config.m_rate = 200.0; }
    m_num_channels = std::clamp<size_t>(num_channels, 1, k_motion_max_channels);
    m_values.assign(m_num_channels * m_config.m_max_points, 0.0f);
    m_gate.assign(m_config.m_max_points, 0);
    m_out_values.assign(m_num_channels * m_config.m_max_points, 0.0f);
    m_out_gate.assign(m_config.m_max_points, 0);
    m_active = false;
    m_num_points = 0;
}

size_t MotionTakeRecorder::buffer_bytes() const {
    return ((m_values.capacity() + m_out_values.capacity()) * sizeof(float)) + m_gate.capacity() +
           m_out_gate.capacity();
}

float MotionTakeRecorder::progress() const {
    if (!m_active) { return 0.0f; }
    const size_t of = m_bars ? m_capacity : m_target;
    if (of == 0) { return 0.0f; }
    return static_cast<float>(
        std::clamp(static_cast<double>(m_count) / static_cast<double>(of), 0.0, 1.0));
}

MotionLoopView MotionTakeRecorder::take() const {
    MotionLoopView view{.m_num_channels = m_num_channels,
                        .m_gate = m_bars ? m_out_gate.data() : m_gate.data(),
                        .m_num_points = m_num_points,
                        .m_timebase = MotionTimebase::Beats,
                        .m_length = m_length,
                        .m_anchor = m_anchor,
                        .m_seam = m_seam};
    const float* values = m_bars ? m_out_values.data() : m_values.data();
    for (size_t c = 0; c < m_num_channels; ++c) {
        view.m_channels[c] = values + (c * m_config.m_max_points);
    }
    return view;
}

MotionTakeRecorder::Start MotionTakeRecorder::start(const MotionTakeStart& s)
    TANH_NONBLOCKING_FUNCTION {
    m_active = false;
    const double bpm = s.m_bpm > 0.0 ? s.m_bpm : 120.0;
    const int num = s.m_sig_num > 0 ? s.m_sig_num : 4;
    const int denom = s.m_sig_denom > 0 ? s.m_sig_denom : 4;
    m_bar_beats = static_cast<double>(num) * 4.0 / static_cast<double>(denom);
    const double bars = loop_length_bars(s.m_length);
    const double loop_bars = bars > 0.0 ? bars : static_cast<double>(k_free_bars);
    const double tpb = std::clamp(std::round(m_config.m_rate * 60.0 / bpm),
                                  static_cast<double>(m_config.m_min_tpb),
                                  static_cast<double>(m_config.m_max_tpb));
    // A whole number of points per bar that fits the loop (16 bars for a free take), and per
    // loop: a fraction of a bar rounds to whole points.
    const double per_bar =
        std::min(std::round(m_bar_beats * tpb),
                 std::floor(static_cast<double>(m_config.m_max_points) / loop_bars));
    const double points = std::round(loop_bars * per_bar);
    if (per_bar < (m_bar_beats * m_config.m_min_tpb) - k_tick_eps ||
        points < static_cast<double>(k_motion_min_points)) {
        return Start::Refused;
    }

    m_bars = bars > 0.0;
    m_until_stopped = !m_bars && s.m_options.m_free == FreeTake::UntilStopped;
    m_replace = m_bars && s.m_options.m_bars == BarsTake::Replace;
    m_hold = m_bars && s.m_options.m_bars == BarsTake::Hold;
    m_stroke_open = false;
    m_stroke_start = 0;
    m_stroke_points = 0;
    m_points_per_bar = static_cast<size_t>(per_bar);
    m_capacity = static_cast<size_t>(points);
    m_tick_step = loop_bars * m_bar_beats / points;
    m_clock = s.m_beat;
    m_count = 0;
    m_touched = false;
    m_full = false;
    m_last_live = false;
    m_last = s.m_values;
    m_seam = 0;
    m_active = true;

    if (!m_bars) {
        m_target = m_points_per_bar;
        m_num_points = 0;
        return Start::Started;
    }

    m_length = bars * m_bar_beats;
    // Replace: the pass starts at the finger and is exactly one length. The loop line's
    // lead would end it early when the touch is not on a downbeat.
    if (m_replace) {
        m_line = s.m_beat;
        m_anchor = wrap_phase(s.m_beat, m_length);
        m_tick_base = s.m_beat;
        m_num_points = m_capacity;
        m_count = 0;
        m_seam = 0;
        return Start::Started;
    }
    m_line = std::floor((s.m_beat / m_length) + k_tick_eps) * m_length;
    m_anchor = wrap_phase(m_line, m_length);
    m_tick_base = m_line;
    m_num_points = m_capacity;
    // The ticks from the loop line to the start: the seed, or lifted at the start position.
    const double ticks = std::ceil(((s.m_beat - m_line) / m_tick_step) - k_tick_eps);
    const size_t lead = std::min(static_cast<size_t>(std::max(ticks, 0.0)), m_capacity - 1);
    bool seeded = !s.m_seed.empty() && s.m_seed.m_timebase == MotionTimebase::Beats &&
                  s.m_seed.m_num_channels == m_num_channels;
    for (size_t c = 0; seeded && c < m_num_channels; ++c) {
        seeded = s.m_seed.m_channels[c] != nullptr;
    }
    if (seeded) {
        seed(s.m_seed);
        m_full = true;
    } else {
        for (size_t i = 0; i < lead; ++i) { write(i, s.m_values, 0); }
    }
    m_count = lead;
    return Start::Started;
}

// The seed as it plays on this take's grid, from the loop line: one interpolation per point.
void MotionTakeRecorder::seed(const MotionLoopView& s) TANH_NONBLOCKING_FUNCTION {
    const auto n = static_cast<double>(s.m_num_points);
    for (size_t i = 0; i < m_capacity; ++i) {
        const double beat = m_line + (static_cast<double>(i) * m_tick_step);
        const double index = wrap_phase(beat - s.m_anchor, s.m_length) * n / s.m_length;
        const size_t g = std::min(static_cast<size_t>(index), s.m_num_points - 1);
        for (size_t c = 0; c < m_num_channels; ++c) {
            channel(c)[i] = catmull_rom_wrap(s.m_channels[c], s.m_num_points, index);
        }
        m_gate[i] = s.m_gate != nullptr ? s.m_gate[g] : 1;
    }
}

void MotionTakeRecorder::write(size_t index,
                               const MotionValues& values,
                               uint8_t gate) TANH_NONBLOCKING_FUNCTION {
    for (size_t c = 0; c < m_num_channels; ++c) { channel(c)[index] = values[c]; }
    m_gate[index] = gate;
    m_last = values;
}

MotionTakeRecorder::Event MotionTakeRecorder::step(bool live,
                                                   const MotionValues& values,
                                                   double slope) TANH_NONBLOCKING_FUNCTION {
    if (!m_active) { return Event::None; }
    Event event = Event::None;

    if (!m_bars) {
        // The release ends it, unless it records until it is stopped.
        if (m_touched && !live && !m_until_stopped) { return finish_free(); }
        if (!m_touched) {
            if (!live) {
                m_clock += slope;  // waits for the touch
                return Event::None;
            }
            m_touched = true;
            m_tick_base = m_clock;
            m_line = m_clock;
        }
        const double next = m_tick_base + (static_cast<double>(m_count) * m_tick_step);
        if (m_clock >= next - k_tick_eps) {
            if (live) {
                write(m_count++, values, 1);
            } else {
                write(m_count++, m_last, 0);  // lifted: where the finger left
            }
            if (m_count >= m_target) {
                if (m_count >= m_capacity) {
                    event = finish_free();
                } else {
                    m_target = std::min(m_target * 2, m_capacity);
                }
            }
        }
        m_clock += slope;
        return event;
    }

    if (m_replace) { return step_replace(live, values, slope); }

    const double next = m_tick_base + (static_cast<double>(m_count) * m_tick_step);
    if (m_clock >= next - k_tick_eps) {
        if (live) {
            write(m_count, values, 1);
            m_touched = true;
            m_seam = (m_count + 1) % m_capacity;
        } else if (!m_full) {
            write(m_count, m_last, 0);
        }
        if (++m_count >= m_capacity) {  // the loop line: the next pass writes over this one
            m_count = 0;
            m_tick_base += m_length;
            m_full = true;
        }
    }
    if (m_last_live && !live) { event = complete_loop(Event::Revision); }
    m_last_live = live;
    m_clock += slope;
    return event;
}

// One length from the finger. A release holds the last value until the length is full, then
// the take finishes. A new press throws away what this pass has written and starts it again.
MotionTakeRecorder::Event MotionTakeRecorder::step_replace(bool live,
                                                          const MotionValues& values,
                                                          double slope) TANH_NONBLOCKING_FUNCTION {
    if (!m_touched) {
        if (!live) {
            m_last_live = false;
            m_clock += slope;
            return Event::None;
        }
        m_tick_base = m_clock;
        m_line = m_clock;
        m_anchor = wrap_phase(m_clock, m_length);
        m_count = 0;
        m_stroke_open = true;
        m_stroke_start = 0;
        m_stroke_points = 0;
    } else if (live && !m_stroke_open) {
        m_tick_base = m_clock;
        m_line = m_clock;
        m_anchor = wrap_phase(m_clock, m_length);
        m_count = 0;
        m_stroke_open = true;
        m_stroke_start = 0;
        m_stroke_points = 0;
        m_full = false;
    }

    const double next = m_tick_base + (static_cast<double>(m_count) * m_tick_step);
    if (m_count < m_capacity && m_clock >= next - k_tick_eps) {
        write(m_count, live ? values : m_last, 1);
        if (live) {
            m_touched = true;
            m_stroke_points = std::min(m_stroke_points + 1, m_capacity);
        }
        ++m_count;
        if (m_count >= m_capacity) {
            m_stroke_open = false;
            m_full = true;
            m_seam = 0;
            m_last_live = live;
            m_clock += slope;
            return complete_loop(Event::Finished);
        }
    }
    if (m_last_live && !live) { m_stroke_open = false; }
    m_last_live = live;
    m_clock += slope;
    return Event::None;
}

// Replace: the stroke that just ended is the loop. Every point it did not draw holds its last
// position, down. Bounded: one pass over the loop. complete_loop rotates the published buffers
// so index 0 is this stroke's first point.
void MotionTakeRecorder::hold_rest() TANH_NONBLOCKING_FUNCTION {
    m_stroke_open = false;
    m_full = true;
    if (m_stroke_points >= m_capacity) { return; }  // it drew the whole loop
    for (size_t k = m_stroke_points; k < m_capacity; ++k) {
        const size_t i = (m_stroke_start + k) % m_capacity;
        for (size_t ch = 0; ch < m_num_channels; ++ch) { channel(ch)[i] = m_last[ch]; }
        m_gate[i] = 1;
    }
    m_seam = m_stroke_start;
}

// Rotate published Replace buffers so index 0 is the finger-down point; the wrap is the seam.
// The working grid stays on the loop line (the next stroke still writes at the transport).
void MotionTakeRecorder::align_replace_to_stroke() TANH_NONBLOCKING_FUNCTION {
    if (!m_replace) { return; }
    const size_t n = m_capacity;
    const size_t origin = m_stroke_start;
    if (origin == 0 || origin >= n) { return; }
    auto rotate_left = [origin, n](auto* p) {
        std::reverse(p, p + origin);
        std::reverse(p + origin, p + n);
        std::reverse(p, p + n);
    };
    for (size_t c = 0; c < m_num_channels; ++c) { rotate_left(out_channel(c)); }
    rotate_left(m_out_gate.data());
    m_anchor = wrap_phase(m_line + (static_cast<double>(origin) * m_tick_step), m_length);
    m_seam = 0;
}

// A BarsN take as a whole loop: the rest of a first pass is lifted at the last position.
void MotionTakeRecorder::hold_until_next_stroke() TANH_NONBLOCKING_FUNCTION {
    if (!m_hold || m_capacity == 0) { return; }
    for (size_t k = 0; k < m_capacity; ++k) {
        const size_t i = (m_count + k) % m_capacity;
        if (m_gate[i] != 0) { break; }
        write(i, m_last, 0);
    }
}

MotionTakeRecorder::Event MotionTakeRecorder::complete_loop(Event event) TANH_NONBLOCKING_FUNCTION {
    hold_until_next_stroke();
    if (!m_full) {
        for (size_t i = m_count; i < m_capacity; ++i) { write(i, m_last, 0); }
        m_full = true;
    }
    fill_gaps();
    align_replace_to_stroke();
    if (event == Event::Finished) { m_active = false; }
    return event;
}

// The loop to hand over: every lifted stretch glides in a straight line from the drawn point
// before it to the drawn point after it, around the loop line. Bounded: one pass over the loop.
void MotionTakeRecorder::fill_gaps() TANH_NONBLOCKING_FUNCTION {
    const size_t n = m_capacity;
    for (size_t c = 0; c < m_num_channels; ++c) { std::copy_n(channel(c), n, out_channel(c)); }
    std::copy_n(m_gate.begin(), n, m_out_gate.begin());
    if (m_hold) { return; }  // the pause already holds the last value, gate closed
    size_t first = 0;
    while (first < n && m_gate[first] == 0) { ++first; }
    if (first == n) { return; }  // nothing drawn
    size_t last = first;         // the drawn point before the stretch
    for (size_t k = 1; k <= n; ++k) {
        const size_t i = (first + k) % n;
        if (m_gate[i] == 0) { continue; }
        const size_t span = (i + n - last) % n;  // to the next drawn point (n: the only one)
        const size_t gap = span == 0 ? n : span;
        for (size_t j = 1; j < gap; ++j) {
            const size_t at = (last + j) % n;
            const float w = static_cast<float>(j) / static_cast<float>(gap);
            for (size_t c = 0; c < m_num_channels; ++c) {
                const float* v = channel(c);
                out_channel(c)[at] = v[last] + ((v[i] - v[last]) * w);
            }
            m_out_gate[at] = 1;
        }
        last = i;
    }
}

// FreeTake::Gesture: trim still tails, publish from the first move (no point before it).
// FreeTake::UntilStopped: keep strokes and pauses; trim only the idle tail before disarm.
MotionTakeRecorder::Event MotionTakeRecorder::finish_free() TANH_NONBLOCKING_FUNCTION {
    m_active = false;
    size_t n = m_count;
    if (m_until_stopped) {
        while (n > 0 && m_gate[n - 1] == 0) { --n; }
        if (n < k_motion_min_points) { return Event::Dropped; }
        if (n < m_count) {
            ++n;  // one lifted point: the last stroke does not flow into the first
        }
    } else {
        if (n < k_motion_min_points) { return Event::Dropped; }
        auto point_distance = [&](size_t i, size_t j) {
            double d = 0.0;
            for (size_t c = 0; c < m_num_channels; ++c) {
                const float* v = channel(c);
                d += std::abs(static_cast<double>(v[i]) - v[j]);
            }
            return d;
        };
        size_t first = 0;
        while (first < n && point_distance(first, 0) <= k_still_distance) { ++first; }
        if (first < n) {
            size_t last = n - 1;
            while (last > 0 && point_distance(last, n - 1) <= k_still_distance) { --last; }
            const size_t end = std::min(n, std::max(last + 2, first + 1));
            if (first > 0) {
                const auto from = static_cast<std::ptrdiff_t>(first);
                const auto to = static_cast<std::ptrdiff_t>(end);
                for (size_t c = 0; c < m_num_channels; ++c) {
                    std::copy(channel(c) + from, channel(c) + to, channel(c));
                }
                std::copy(m_gate.begin() + from, m_gate.begin() + to, m_gate.begin());
            }
            m_line += static_cast<double>(first) * m_tick_step;
            n = end - first;
        }
        if (n < k_motion_min_points) { return Event::Dropped; }
    }
    const double beats = static_cast<double>(n) * m_tick_step;
    const double snapped = snap_bars(beats / m_bar_beats);
    m_length = snapped * m_bar_beats;
    // A whole-bar length starts on a bar line. A quarter or a half starts on that division.
    const double grid = (snapped < 1.0 ? snapped : 1.0) * m_bar_beats;
    m_anchor = wrap_phase(std::round(m_line / grid) * grid, m_length);
    m_num_points = n;
    m_seam = 0;  // open path, not a Bars loop replace stroke
    return Event::Finished;
}

MotionTakeRecorder::Event MotionTakeRecorder::end() TANH_NONBLOCKING_FUNCTION {
    if (!m_active) { return Event::None; }
    if (!m_touched) {
        m_active = false;
        return Event::Cancelled;
    }
    if (!m_bars) { return finish_free(); }
    if (m_replace && m_count < m_capacity) {
        // Stopped mid-pass: the rest of the length holds the last value.
        for (size_t i = m_count; i < m_capacity; ++i) { write(i, m_last, 1); }
        m_count = m_capacity;
        m_full = true;
        m_stroke_open = false;
        m_seam = 0;
        m_stroke_start = 0;
    } else if (m_stroke_open) {
        hold_rest();
    }
    return complete_loop(Event::Finished);
}

}  // namespace thl::inline THL_ABI_NAMESPACE::modulation::detail
