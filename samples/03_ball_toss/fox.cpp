#include "fox.hpp"

#include <bytee/math/scalar.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace bytee::samples {

namespace {

constexpr float k_walk_speed = 0.9f; // m/s, with the Walk clip at its own pace
constexpr float k_run_speed = 4.0f;  // m/s, with the Run clip at its own pace
constexpr float k_turn_rate = 3.0f;  // radians per second
constexpr float k_radius = 0.25f;    // meters: the fox's footprint against walls
constexpr float k_height = 0.6f;     // meters: its controller's capsule
constexpr float k_field_radius = 11.0f;
constexpr float k_flee_time = 2.5f; // seconds

float uniform(std::mt19937& random, float low, float high) {
    return std::uniform_real_distribution<float>{low, high}(random);
}

} // namespace

std::unique_ptr<Fox> Fox::create(const Species& species, Playground& level, math::Vec3 position, float heading) {
    auto fox = std::make_unique<Fox>(species, position, heading);
    // Light enough that a fully charged ball knocks it down and a gentle one only makes it stagger.
    fox->body_ = PhysicalBody::create(species, level.world(), level.character_layer(), fox->animator_.pose(), position,
                                      heading, {.knock_down_speed = 1.2f, .get_up_delay = 1.2f});
    fox->mover_ = Mover::create(level, position, k_radius, k_height);
    return fox->body_ && fox->mover_ ? std::move(fox) : nullptr;
}

Fox::Fox(const Species& species, math::Vec3 position, float heading)
    : species_(&species)
    , animator_(species.skeleton())
    , position_(position)
    , heading_(heading)
    , goal_(position) {
    set_mood(FoxMood::Looking, 1.0f);
    animator_.update(0.0f);
}

void Fox::update(float seconds, const Playground& level, std::mt19937& random) {
    if (!body_->is_up()) { // falling, lying or getting up: the physics owns the body; the feet follow it
        position_ = level.on_ground(body_->position());
        heading_ = body_->heading();
        mover_->place(position_);
    } else {
        mood_time_ -= seconds;
        switch (mood_) {
        case FoxMood::Looking:
            if (mood_time_ <= 0.0f) {
                const float angle = uniform(random, 0.0f, 2.0f * std::numbers::pi_v<float>);
                goal_ = math::Vec3{std::sin(angle), 0.0f, std::cos(angle)} * uniform(random, 0.0f, k_field_radius);
                set_mood(FoxMood::Wandering, 0.0f);
            }
            break;
        case FoxMood::Wandering:
            if (!walk(seconds, k_walk_speed) || math::distance(goal_, position_) < 0.5f) {
                set_mood(FoxMood::Looking, uniform(random, 1.5f, 4.0f));
            }
            break;
        case FoxMood::Fleeing:
            walk(seconds, k_run_speed);
            if (mood_time_ <= 0.0f) {
                set_mood(FoxMood::Looking, uniform(random, 0.5f, 1.5f));
            }
            break;
        }
    }
    animator_.update(seconds);
    body_->drive(animator_.pose(), position_, heading_, seconds);
}

void Fox::hit(anim::JointIndex joint, math::Vec3 impulse) {
    body_->hit(joint, impulse);
    goal_ = body_->position() - math::Vec3{impulse.x, 0.0f, impulse.z}; // where the hit came from
    set_mood(FoxMood::Fleeing, k_flee_time);
}

void Fox::set_mood(FoxMood mood, float seconds) {
    const bool changed = mood != mood_;
    mood_ = mood;
    mood_time_ = seconds;
    if (!changed && animator_.state() != nullptr) {
        return;
    }
    switch (mood) {
    case FoxMood::Looking: static_cast<void>(animator_.play(species_->clip("Survey"))); break;
    case FoxMood::Wandering: static_cast<void>(animator_.play(species_->clip("Walk"))); break;
    case FoxMood::Fleeing: static_cast<void>(animator_.play(species_->clip("Run"))); break;
    }
}

// Toward the goal when wandering, away from it when fleeing; back into the field when outside it. Its controller
// slides it along walls and up steps and ramps.
bool Fox::walk(float seconds, float speed) {
    math::Vec3 to = mood_ == FoxMood::Fleeing ? position_ - goal_ : goal_ - position_;
    if (math::length(position_) > k_field_radius) {
        to = -position_;
    }
    const float turn = math::wrap_angle(std::atan2(to.x, to.z) - heading_);
    heading_ = math::wrap_angle(heading_ + std::clamp(turn, -k_turn_rate * seconds, k_turn_rate * seconds));
    mover_->move(math::Vec3{std::sin(heading_), 0.0f, std::cos(heading_)} * speed, seconds);
    const math::Vec3 moved = mover_->position();
    const math::Vec3 step = moved - position_;
    const bool progressed = math::length(math::Vec3{step.x, 0.0f, step.z}) >= 0.5f * speed * seconds;
    position_ = moved;
    return progressed;
}

} // namespace bytee::samples
