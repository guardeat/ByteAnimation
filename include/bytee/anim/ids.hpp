#pragma once

// Strong ids: typed handles to the entries of a motion builder, a program or a goal set (a parameter, a mask, a goal).
// Ids of different kinds do not mix, and a default-constructed id is invalid (it refers to nothing).

#include <bytee/anim/config.hpp>

#include <cstdint>
#include <limits>

namespace bytee::anim {

enum class IdKind : std::uint8_t { Param, Mask, Goal };

template <IdKind Kind_>
class Id {
private:
    static constexpr std::uint32_t k_invalid = std::numeric_limits<std::uint32_t>::max();
    std::uint32_t index_ = k_invalid;

public:
    constexpr Id() noexcept = default;
    constexpr explicit Id(std::uint32_t index) noexcept
        : index_(index) {}

    [[nodiscard]] constexpr bool is_valid() const noexcept { return index_ != k_invalid; }
    // Position in its builder or program (valid ids only; asserted).
    [[nodiscard]] constexpr std::uint32_t index() const noexcept {
        BYTEE_ANIM_ASSERT(is_valid(), "invalid id");
        return index_;
    }

    friend constexpr bool operator==(Id, Id) noexcept = default;
};

// A named float parameter of a program (MotionBuilder::param, Program::find_param).
using Param = Id<IdKind::Param>;
// Per-joint weights limiting a blend or additive layer to part of the skeleton (MotionBuilder::mask).
using Mask = Id<IdKind::Mask>;
// A goal added to a Goals set or a Character (Goals::add, Character::add_goal).
using GoalId = Id<IdKind::Goal>;

} // namespace bytee::anim
