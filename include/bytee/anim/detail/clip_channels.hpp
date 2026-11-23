#pragma once

// Internal: how Clip stores its keys and how ClipBuilder collects them. Not part of the public API.

#include <bytee/anim/error.hpp>
#include <bytee/anim/key.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace bytee::anim::detail {

// One channel for every joint, structure-of-arrays because sampling walks it every frame: joint j's keys are
// [offsets[j], offsets[j + 1]) in times / values (at least one key per joint).
template <class Value_>
struct Channel {
    std::vector<std::uint32_t> offsets; // joint count + 1
    std::vector<float> times;
    std::vector<Value_> values;
    std::vector<Interpolation> interpolation; // per joint
};

// One `Of_<value type>` per channel. The member order is the channel order everywhere (file format included).
template <template <class> class Of_>
struct PerChannel {
    Of_<math::Vec3> translations;
    Of_<math::Quat> rotations;
    Of_<math::Vec3> scales;
    Of_<float> stiffness;
};

using ClipChannels = PerChannel<Channel>;

// The keys ClipBuilder collected for one channel of one joint, by joint name.
template <class Value_>
struct Track {
    std::string joint;
    std::vector<Key<Value_>> keys;
    Interpolation interpolation = Interpolation::Linear;
};

template <class Value_>
using Tracks = std::vector<Track<Value_>>;

using ClipTracks = PerChannel<Tracks>;

// Calls `function(channel_name, a.<channel>, b.<channel>, ...)` for each channel in order ("translation", "rotation",
// "scale", "stiffness") and stops at the first error.
template <class Function_, class... PerChannel_>
    requires std::is_invocable_r_v<Result<void>, Function_&, std::string_view,
                                   decltype((std::declval<PerChannel_&>().translations))...>
Result<void> for_each_channel(Function_&& function, PerChannel_&... per_channel) {
    Result<void> result = function(std::string_view{"translation"}, per_channel.translations...);
    if (result) {
        result = function(std::string_view{"rotation"}, per_channel.rotations...);
    }
    if (result) {
        result = function(std::string_view{"scale"}, per_channel.scales...);
    }
    if (result) {
        result = function(std::string_view{"stiffness"}, per_channel.stiffness...);
    }
    return result;
}

} // namespace bytee::anim::detail
