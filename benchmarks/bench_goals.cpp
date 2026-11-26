// Foot placement on uneven ground.

#include "suites.hpp"

#include <bytee/anim/goals.hpp>

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace bytee::benchmarks {

namespace {

// Rolling ground: a capture-less query, so the cost measured is the goal's, not the terrain's.
std::optional<anim::GroundHit> rolling_ground(math::Vec3 position) {
    const float slope = 0.1f * std::cos(position.x);
    return anim::GroundHit{.height = 0.1f * std::sin(position.x),
                           .normal = math::normalize(math::Vec3{-slope, 1.0f, 0.0f})};
}

} // namespace

void run_goals(Harness& harness, Scene& scene) {
    std::vector<std::unique_ptr<anim::Goals>> goal_sets;
    goal_sets.reserve(scene.characters);
    for (std::size_t c = 0; c < scene.characters; ++c) {
        auto goals = std::make_unique<anim::Goals>(scene.skeleton);
        goals->add(*anim::foot_placement_goal(scene.skeleton, "joint_0", {"joint_70", "joint_90"}, rolling_ground));
        goal_sets.push_back(std::move(goals));
        scene.clip.sample(static_cast<float>(c) * 0.0137f, scene.poses[c]); // feet at different heights
    }
    harness.measure("Goals::apply (feet, 2 legs)", scene.joints(), "joint", [&] {
        float sum = 0.0f;
        for (std::size_t c = 0; c < scene.characters; ++c) {
            goal_sets[c]->apply(scene.poses[c], 0.016f);
            sum += checksum(scene.poses[c]);
        }
        return sum;
    });
}

} // namespace bytee::benchmarks
