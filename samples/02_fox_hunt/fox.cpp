#include "fox.hpp"

#include "skinning.hpp"

#include <bytee/math/scalar.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace bytee::samples {

namespace {

constexpr float k_walk_speed = 0.9f;     // m/s, with the Walk clip at its own pace
constexpr float k_run_speed = 4.0f;      // m/s, with the Run clip at its own pace
constexpr float k_turn_rate = 3.0f;      // radians per second
constexpr float k_scare_distance = 5.0f; // meters: a hunter this close makes foxes run
constexpr float k_bone_reach = 0.09f;    // meters: how close to a bone a bullet must pass

float uniform(std::mt19937& random, float low, float high) {
    return std::uniform_real_distribution<float>{low, high}(random);
}

math::Vec3 random_point(std::mt19937& random, float radius) {
    const float angle = uniform(random, 0.0f, 2.0f * std::numbers::pi_v<float>);
    const float distance = radius * std::sqrt(uniform(random, 0.0f, 1.0f));
    return {std::sin(angle) * distance, 0.0f, std::cos(angle) * distance};
}

// The distance along the ray (origin + t * direction, unit direction) to its closest approach to segment [a, b], when
// that approach is within `reach`.
std::optional<float> ray_meets_segment(math::Vec3 origin, math::Vec3 direction, math::Vec3 a, math::Vec3 b,
                                       float reach) {
    const math::Vec3 segment = b - a;
    const math::Vec3 offset = origin - a;
    const float length_squared = math::dot(segment, segment);
    const float along_ray = math::dot(direction, segment);
    const float denominator = length_squared - along_ray * along_ray;
    float s = 0.0f; // along the segment, [0, 1]
    if (denominator > 1e-8f) {
        s = std::clamp((math::dot(segment, offset) - along_ray * math::dot(direction, offset)) / denominator, 0.0f,
                       1.0f);
    }
    const math::Vec3 point = a + segment * s;
    const float t = std::max(math::dot(point - origin, direction), 0.0f);
    if (math::distance(origin + direction * t, point) > reach) {
        return std::nullopt;
    }
    return t;
}

} // namespace

Fox::Fox(const Species& species, anim::PhysicsWorld& world, math::Vec3 position, float heading, std::mt19937& random)
    : species_(&species)
    , animator_(species.skeleton())
    , position_(position)
    , heading_(heading)
    , goal_(position)
    , pose_(species.skeleton())
    , model_(species.skeleton().joint_count())
    , joints_(species.model.asset.skins[0].joints.size()) {
    set_mood(FoxMood::Surveying, uniform(random, 0.5f, 3.0f));
    animator_.update(0.0f);
    const math::Transform placement = species.placement(position_, heading_);
    if (species.ragdoll) {
        anim::Result<anim::Ragdoll> ragdoll =
            world.create_ragdoll(species.skeleton(), *species.ragdoll, placement, animator_.pose());
        if (ragdoll) {
            body_.emplace(*std::move(ragdoll), species.skeleton(), placement,
                          anim::ReactionOptions{.knock_down_speed = 0.5f,
                                                .fall_stiffness = 0.0f, // limp when dead: the body can sleep
                                                .get_up_delay = std::nullopt,
                                                .forward = species.facing});
        }
    }
    finish();
}

void Fox::update(float seconds, math::Vec3 hunter, std::mt19937& random) {
    if (mood_ == FoxMood::Dead) {
        mood_time_ += seconds; // the ragdoll alone moves it: no animation to follow
    } else {
        think(seconds, hunter, random);
        animator_.update(seconds);
    }
    if (body_) {
        body_->set_placement(species_->placement(position_, heading_));
        body_->drive(animator_.pose(), seconds);
    }
}

void Fox::finish() {
    math::Transform placement = species_->placement(position_, heading_);
    if (body_) {
        body_->read_pose(pose_);
        placement = body_->placement();
        placement.scale = math::Vec3{species_->scale, species_->scale, species_->scale};
    } else {
        pose_ = animator_.pose();
    }
    placed_ = math::to_mat4(placement);
    anim::to_model_matrices(species_->skeleton(), pose_, model_);
    skin_matrices(species_->model.asset.skins[0], model_, placed_, joints_);
}

std::optional<FoxHit> Fox::intersect(math::Vec3 origin, math::Vec3 direction) const noexcept {
    const anim::Skeleton& skeleton = species_->skeleton();
    std::optional<FoxHit> nearest;
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const anim::JointIndex parent = skeleton.parent(joint);
        if (parent == anim::k_no_parent) {
            continue;
        }
        const math::Vec3 a = math::transform_point(placed_, model_[parent].columns[3].xyz());
        const math::Vec3 b = math::transform_point(placed_, model_[joint].columns[3].xyz());
        const std::optional<float> t = ray_meets_segment(origin, direction, a, b, k_bone_reach);
        if (t && (!nearest || *t < nearest->distance)) {
            nearest = FoxHit{.distance = *t, .joint = joint};
        }
    }
    return nearest;
}

void Fox::shoot(anim::JointIndex joint, math::Vec3 impulse) noexcept {
    if (mood_ == FoxMood::Dead) {
        return;
    }
    if (body_) {
        body_->hit(joint, impulse);
        body_->fall(); // any bullet is fatal, however light the push
    }
    set_mood(FoxMood::Dead, 0.0f);
}

void Fox::startle(math::Vec3 from) noexcept {
    if (mood_ == FoxMood::Dead) {
        return;
    }
    goal_ = from;
    set_mood(FoxMood::Fleeing, 3.0f);
}

math::Vec3 Fox::center() const noexcept {
    return math::transform_point(placed_, model_[std::min<std::size_t>(2, model_.size() - 1)].columns[3].xyz());
}

void Fox::set_mood(FoxMood mood, float seconds) noexcept {
    const bool changed = mood != mood_;
    mood_ = mood;
    mood_time_ = seconds;
    if (!changed && mood != FoxMood::Surveying) {
        return;
    }
    switch (mood) {
    case FoxMood::Surveying: (void)animator_.play(species_->clip("Survey")); break;
    case FoxMood::Wandering: (void)animator_.play(species_->clip("Walk")); break;
    case FoxMood::Fleeing: (void)animator_.play(species_->clip("Run")); break;
    case FoxMood::Dead: break; // the ragdoll takes over
    }
}

void Fox::think(float seconds, math::Vec3 hunter, std::mt19937& random) noexcept {
    if (mood_ != FoxMood::Fleeing && math::distance(hunter, position_) < k_scare_distance) {
        startle(hunter);
    }
    switch (mood_) {
    case FoxMood::Surveying:
        mood_time_ -= seconds;
        if (mood_time_ <= 0.0f) {
            goal_ = random_point(random, k_field_radius);
            set_mood(FoxMood::Wandering, 0.0f);
        }
        break;
    case FoxMood::Wandering:
        walk(seconds, goal_, k_walk_speed, false);
        if (math::distance(goal_, position_) < 0.5f) {
            set_mood(FoxMood::Surveying, uniform(random, 1.5f, 4.0f));
        }
        break;
    case FoxMood::Fleeing:
        walk(seconds, goal_, k_run_speed, true);
        mood_time_ -= seconds;
        if (mood_time_ <= 0.0f) {
            goal_ = random_point(random, k_field_radius);
            set_mood(FoxMood::Wandering, 0.0f);
        }
        break;
    case FoxMood::Dead: break;
    }
}

// Turns toward (or away from) a point and moves forward, staying inside the field.
void Fox::walk(float seconds, math::Vec3 toward, float speed, bool away) noexcept {
    math::Vec3 to = away ? position_ - toward : toward - position_;
    if (math::length(position_) > k_field_radius) {
        to = -position_; // back into the field
    }
    const float wanted = std::atan2(to.x, to.z);
    const float turn = math::wrap_angle(wanted - heading_);
    heading_ += std::clamp(turn, -k_turn_rate * seconds, k_turn_rate * seconds);
    position_ += math::Vec3{std::sin(heading_), 0.0f, std::cos(heading_)} * (speed * seconds);
}

} // namespace bytee::samples
