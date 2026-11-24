#pragma once

// Strong ids: typed handles to the entries of a motion builder, a program, a goal set or a character (a parameter, a
// mask, a goal, a layer). Ids of different kinds do not mix, and a default-constructed id is invalid (it refers to
// nothing). Each kind is a tag type, so other modules define their own ids without touching this header.

#include <bytee/anim/config.hpp>

#include <concepts>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace bytee::anim {

// A tag naming a kind of id: any class type (usually declared and never defined).
template <class Type_>
concept IdTag = std::is_class_v<Type_>;

template <IdTag Tag_>
class Id {
private:
    static constexpr std::uint32_t k_invalid = std::numeric_limits<std::uint32_t>::max();
    std::uint32_t index_ = k_invalid;

public:
    constexpr Id() noexcept = default;
    constexpr explicit Id(std::uint32_t index) noexcept
        : index_(index) {}

    [[nodiscard]] constexpr bool is_valid() const noexcept { return index_ != k_invalid; }
    // Position in its builder, program, goal set or character (valid ids only; asserted).
    [[nodiscard]] constexpr std::uint32_t index() const noexcept {
        BYTEE_ANIM_ASSERT(is_valid(), "invalid id");
        return index_;
    }

    friend constexpr bool operator==(Id, Id) noexcept = default;
};

namespace tags {
struct Param;
struct Mask;
struct Goal;
struct Layer;
} // namespace tags

// A named float parameter of a program (MotionBuilder::param, Program::find_param).
using ParamId = Id<tags::Param>;
// Per-joint weights limiting a blend or additive layer to part of the skeleton (MotionBuilder::mask).
using MaskId = Id<tags::Mask>;
// A goal added to a Goals set (Goals::add; a Character's through Character::goals()).
using GoalId = Id<tags::Goal>;
// A layer played over a character's base motion (Character::add_layer).
using LayerId = Id<tags::Layer>;

} // namespace bytee::anim
