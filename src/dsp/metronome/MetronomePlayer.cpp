#include <tanh/core/AbiNamespace.h>
#include <tanh/core/BufferView.h>
#include <tanh/dsp/metronome/MetronomePlayer.h>
#include <tanh/dsp/transport/TransportClock.h>
#include <tanh/dsp/transport/TransportInfo.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace thl::inline THL_ABI_NAMESPACE::dsp::metronome {

// ── Voice ─────────────────────────────────────────────────────────────────────

void MetronomePlayerImpl::Voice::trigger(float sample_rate,
                                         float in_freq,
                                         float in_gain,
                                         float release_ms) {
    m_phase = 0.0f;
    m_freq = in_freq;
    m_gain = in_gain;

    m_env.set_sample_rate(sample_rate);
    m_env.set_parameters(k_attack_ms, k_attack_ms, 1.0f, release_ms, 0.0f, 0.0f, 1.0f);
    m_env.reset();
    m_env.note_on();
}

float MetronomePlayerImpl::Voice::tick(float sample_rate) {
    if (!m_env.is_active()) { return 0.0f; }

    if (m_env.get_state() == thl::dsp::utils::ADSR::State::SUSTAIN) { m_env.note_off(); }

    const float envelope = m_env.process();
    const float sample = std::sin(m_phase * 2.0f * std::numbers::pi_v<float>);
    m_phase += m_freq / sample_rate;
    if (m_phase >= 1.0f) { m_phase -= 1.0f; }
    return m_gain * envelope * sample;
}

// ── MetronomePlayer ───────────────────────────────────────────────────────────

MetronomePlayerImpl::MetronomePlayerImpl(transport::TransportClock& clock) : m_clock(clock) {}

void MetronomePlayerImpl::prepare(const double& sample_rate,
                                  const size_t& /*samples_per_block*/,
                                  const size_t& /*num_channels*/) {
    m_sample_rate = sample_rate;
}

void MetronomePlayerImpl::set_run(Run run) noexcept { m_run = run; }

void MetronomePlayerImpl::process(thl::core::BufferView buffer, uint32_t modulation_offset) {
    const auto& info = m_clock.block_info();
    render(buffer,
           info.m_beat_position,
           info.m_beats_per_sample,
           info.m_sig_num,
           info.m_sig_denom,
           m_clock.is_playing(),
           modulation_offset);
}

void MetronomePlayerImpl::process_at(thl::core::BufferView buffer,
                                     double beat,
                                     double beats_per_sample,
                                     int sig_num,
                                     int sig_denom,
                                     uint32_t modulation_offset) {
    render(buffer, beat, beats_per_sample, sig_num, sig_denom, beats_per_sample > 0.0,
           modulation_offset);
}

void MetronomePlayerImpl::render(thl::core::BufferView buffer,
                                 double beat_start,
                                 double bps,
                                 int sig_num,
                                 int sig_denom,
                                 bool clock_playing,
                                 uint32_t modulation_offset) {
    const auto frame_count = static_cast<uint32_t>(buffer.get_num_samples());
    const auto num_channels = buffer.get_num_channels();
    const bool enabled = get_parameter_bool(Enabled, modulation_offset);
    // 0 writes nothing: no new click, and a click that is still ringing is not added.
    const bool audible = get_parameter_float(Gain, modulation_offset) > 0.0f;
    const int num = sig_num > 0 ? sig_num : 4;
    const int den = sig_denom > 0 ? sig_denom : 4;
    const double bar_size = transport::beats_per_division(transport::Division::Bar, num, den);

    const bool follow = m_run == Run::FollowClock;
    const bool recording = m_run == Run::Recording;
    // The clock's resolved slope, not bpm / (60 * sample rate): a block the clock
    // re-sloped onto the previous one's end places its clicks where its beats are,
    // so a boundary on a block edge sounds once. Recording follows the beat it was
    // given even when that clock is stopped.
    const bool schedule =
        enabled && bps > 0.0 && bar_size > 0.0 && (follow ? clock_playing : recording);

    const auto rhythm = recording
                            ? transport::Division::Beat
                            : transport::division_from_int(get_parameter_int(Rhythm, modulation_offset));
    const double div_size = transport::beats_per_division(rhythm, num, den);
    const bool div_distinct = div_size != bar_size && div_size > 0.0;

    // The same bar line and the same truncated sample as FilePlayer::launch_sample.
    double next_bar = transport::next_division_beat(beat_start, transport::Division::Bar, num, den);
    double next_div =
        div_distinct ? transport::next_division_beat(beat_start, rhythm, num, den) : 0.0;

    const auto offset_for = [&](double next_beat) -> uint32_t {
        return transport::sample_at_beat(beat_start, bps, next_beat, frame_count);
    };

    uint32_t bar_off = schedule ? offset_for(next_bar) : frame_count;
    uint32_t div_off = schedule && div_distinct ? offset_for(next_div) : frame_count;

    for (uint32_t i = 0; i < frame_count; ++i) {
        if (bar_off < frame_count && i == bar_off) {
            if (audible) { trigger_accent(); }
            next_bar += bar_size;
            bar_off = offset_for(next_bar);
            // A division boundary that coincides with a bar is absorbed by the
            // accent — advance it so we don't fire a redundant click.
            if (div_distinct && div_off == i) {
                next_div += div_size;
                div_off = offset_for(next_div);
            }
        } else if (div_distinct && div_off < frame_count && i == div_off) {
            if (audible) { trigger_click(); }
            next_div += div_size;
            div_off = offset_for(next_div);
        }

        const float s = tick_voices();
        if (!audible) { continue; }
        for (size_t ch = 0; ch < num_channels; ++ch) { buffer.get_write_pointer(ch)[i] += s; }
    }
}

// ── Virtual defaults ──────────────────────────────────────────────────────────

void MetronomePlayerImpl::trigger_accent() {
    const auto sr = static_cast<float>(m_sample_rate);
    const float gain = get_parameter_float(Gain) * k_accent_gain_factor;
    if (!(gain > 0.0f)) { return; }
    pick_voice().trigger(sr, k_accent_freq, gain, k_accent_decay_ms);
}

void MetronomePlayerImpl::trigger_click() {
    const auto sr = static_cast<float>(m_sample_rate);
    const float gain = get_parameter_float(Gain) * k_click_gain_factor;
    if (!(gain > 0.0f)) { return; }
    pick_voice().trigger(sr, k_click_freq, gain, k_click_decay_ms);
}

float MetronomePlayerImpl::tick_voices() {
    const auto sr = static_cast<float>(m_sample_rate);
    float s = 0.0f;
    for (auto& v : m_voices) { s += v.tick(sr); }
    return s;
}

// ── Private helpers ───────────────────────────────────────────────────────────

MetronomePlayerImpl::Voice& MetronomePlayerImpl::pick_voice() {
    Voice* quietest = &m_voices[0];
    for (auto& v : m_voices) {
        if (v.m_env.get_current_level() < quietest->m_env.get_current_level()) { quietest = &v; }
    }
    return *quietest;
}

}  // namespace thl::inline THL_ABI_NAMESPACE::dsp::metronome
