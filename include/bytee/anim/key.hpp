#pragma once

// Keys: a time and a value. A track is the keys of one channel (translation, rotation, scale or stiffness) of one
// joint; Interpolation says how a track moves between its keys.

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstdint>

namespace bytee::anim {

namespace math = bytee::math;

template <class Value_>
struct Key {
    float time = 0.0f; // seconds
    Value_ value{};
};

using TranslationKey = Key<math::Vec3>;
using RotationKey = Key<math::Quat>;
using ScaleKey = Key<math::Vec3>;
using StiffnessKey = Key<float>;

enum class Interpolation : std::uint8_t {
    Linear, // lerp; rotations nlerp along the shortest path
    Step,   // the previous key's value until the next key
};

} // namespace bytee::anim
