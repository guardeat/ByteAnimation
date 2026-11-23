#include "program_data.hpp"

#include <bytee/anim/detail/clip_clocks.hpp>
#include <bytee/anim/motion.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace bytee::anim::detail {

namespace {

// A cycle position wrapped into [0, 1).
[[nodiscard]] float wrap_cycle(float cycle) noexcept {
    float wrapped = std::fmod(cycle, 1.0f);
    if (wrapped < 0.0f) {
        wrapped += 1.0f;
    }
    return wrapped < 1.0f ? wrapped : 0.0f;
}

} // namespace

ClipClocks::ClipClocks(const ProgramData& program)
    : program_(&program)
    , times_(program.clip_slots.size())
    , advances_(program.clip_slots.size())
    , cycles_(program.blend_spaces.size()) {
    reset();
}

void ClipClocks::set_time(std::size_t slot, float seconds) noexcept {
    BYTEE_ANIM_ASSERT(slot < times_.size(), "clip slot {} out of range [0, {})", slot, times_.size());
    const ClipSlot& clip = program_->clip_slots[slot];
    times_[slot] = clip.clip->wrap_time(seconds, clip.options.wrap);
}

void ClipClocks::set_cycle(std::size_t space, float cycle) noexcept {
    BYTEE_ANIM_ASSERT(space < cycles_.size(), "blend space {} out of range [0, {})", space, cycles_.size());
    cycles_[space] = wrap_cycle(cycle);
    follow_cycle(space);
}

void ClipClocks::update(float seconds, std::span<const float> blend_weights) noexcept {
    for (std::size_t slot = 0; slot < times_.size(); ++slot) {
        const ClipSlot& clip = program_->clip_slots[slot];
        if (!clip.synced) {
            const float before = times_[slot];
            times_[slot] = clip.clip->wrap_time(before + seconds * clip.options.speed, clip.options.wrap);
            advances_[slot] = clip.options.wrap == Wrap::Loop ? seconds * clip.options.speed : times_[slot] - before;
        }
    }
    for (std::size_t space = 0; space < cycles_.size(); ++space) {
        const BlendSpace& desc = program_->blend_spaces[space];
        if (desc.sync) {
            update_synced_space(space, seconds, desc.weights_in(blend_weights));
        }
    }
}

void ClipClocks::update_synced_space(std::size_t space, float seconds, std::span<const float> weights) noexcept {
    const std::span<const BlendSpace::Sample> samples = program_->blend_spaces[space].samples;
    const float step = cycle_rate(space, weights) * seconds;
    std::array<float, k_max_blend_samples> before{};
    for (std::size_t i = 0; i < samples.size(); ++i) {
        before[i] = samples[i].synced_slot ? times_[*samples[i].synced_slot] : 0.0f;
    }
    cycles_[space] = wrap_cycle(cycles_[space] + step);
    follow_cycle(space);
    // Advances: the time difference, unwrapped in the direction the cycle moved (less than one loop per update).
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (!samples[i].synced_slot) {
            continue;
        }
        const std::size_t slot = *samples[i].synced_slot;
        const float duration = program_->clip_slots[slot].clip->duration();
        float advance = times_[slot] - before[i];
        if (step > 0.0f && advance < 0.0f) {
            advance += duration;
        } else if (step < 0.0f && advance > 0.0f) {
            advance -= duration;
        }
        advances_[slot] = advance;
    }
}

// The cycle advances at the blend of the clips' rates (cycles per second). Clip i runs through its k_i segments per
// cycle; at the current cycle position, one segment takes segment_duration seconds.
float ClipClocks::cycle_rate(std::size_t space, std::span<const float> weights) const noexcept {
    const std::span<const BlendSpace::Sample> samples = program_->blend_spaces[space].samples;
    float rate = 0.0f;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (!samples[i].synced_slot || weights[i] <= 0.0f) {
            continue;
        }
        const ClipSlot& clip = program_->clip_slots[*samples[i].synced_slot];
        const auto segments = static_cast<float>(clip.clip->phase_segments());
        const float segment = clip.clip->segment_duration(cycles_[space] * segments);
        if (segment > 0.0f) {
            rate += weights[i] * clip.options.speed / (segment * segments);
        }
    }
    return rate;
}

void ClipClocks::follow_cycle(std::size_t space) noexcept {
    const BlendSpace& desc = program_->blend_spaces[space];
    if (!desc.sync) {
        return;
    }
    for (const BlendSpace::Sample& sample : desc.samples) {
        if (sample.synced_slot) {
            const Clip& clip = *program_->clip_slots[*sample.synced_slot].clip;
            times_[*sample.synced_slot] =
                clip.time_at_phase(cycles_[space] * static_cast<float>(clip.phase_segments()));
        }
    }
}

void ClipClocks::reset() noexcept {
    for (std::size_t slot = 0; slot < times_.size(); ++slot) {
        set_time(slot, program_->clip_slots[slot].options.start_time);
    }
    std::ranges::fill(advances_, 0.0f);
    std::ranges::fill(cycles_, 0.0f);
    for (std::size_t space = 0; space < cycles_.size(); ++space) {
        follow_cycle(space);
    }
}

} // namespace bytee::anim::detail
