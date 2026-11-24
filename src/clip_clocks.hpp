#pragma once

// Private: ClipClocks, the clocks of one program state (held by ProgramState through its data).

#include <bytee/anim/config.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace bytee::anim::detail {

struct ProgramData;

// Every clip slot's time and its movement during the last update, and every synced blend space's cycle position.
// Clips of synced blend spaces follow their space's cycle; the others advance on their own.
class ClipClocks {
private:
    const ProgramData* program_;
    std::vector<float> times_;    // per clip slot, wrapped
    std::vector<float> advances_; // per clip slot: seconds moved during the last update (signed, loops unwrapped)
    std::vector<float> cycles_;   // per blend space: position in the cycle, [0, 1) (synced spaces)

public:
    // Every clock at its start.
    explicit ClipClocks(const ProgramData& program);

    [[nodiscard]] float time(std::size_t slot) const noexcept {
        BYTEE_ANIM_ASSERT(slot < times_.size(), "clip slot {} out of range [0, {})", slot, times_.size());
        return times_[slot];
    }
    [[nodiscard]] float advance(std::size_t slot) const noexcept {
        BYTEE_ANIM_ASSERT(slot < advances_.size(), "clip slot {} out of range [0, {})", slot, advances_.size());
        return advances_[slot];
    }
    [[nodiscard]] float cycle(std::size_t space) const noexcept {
        BYTEE_ANIM_ASSERT(space < cycles_.size(), "blend space {} out of range [0, {})", space, cycles_.size());
        return cycles_[space];
    }
    [[nodiscard]] std::span<const float> times() const noexcept { return times_; }
    [[nodiscard]] std::span<const float> advances() const noexcept { return advances_; }

    // Places clip `slot` at `seconds`, wrapped by its clip options.
    void set_time(std::size_t slot, float seconds) noexcept;
    // Moves synced blend space `space` to `cycle` (wrapped into [0, 1)) and its clips with it.
    void set_cycle(std::size_t space, float cycle) noexcept;

    // Advances every clip by `seconds` times its speed. A synced space's cycle advances at the rate of its clips
    // blended by `blend_weights` (every blend space's sample weights; current for the synced spaces).
    void update(float seconds, std::span<const float> blend_weights) noexcept;

    // Every clock back to its start.
    void reset() noexcept;

private:
    void update_synced_space(std::size_t space, float seconds, std::span<const float> weights) noexcept;
    // Cycles per second of synced space `space` at its current cycle position.
    [[nodiscard]] float cycle_rate(std::size_t space, std::span<const float> weights) const noexcept;
    // Places the clips of synced space `space` at its cycle position.
    void follow_cycle(std::size_t space) noexcept;
};

} // namespace bytee::anim::detail
