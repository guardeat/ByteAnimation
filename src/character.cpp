#include "validation.hpp"

#include <bytee/anim/character.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::anim {

namespace {

// True when looping playback from `time - advance` to `time` (time already wrapped) crosses `moment`: forwards in
// (start, time], backwards in [time, start). A full loop or more crosses everything.
[[nodiscard]] bool crossed(float moment, float time, float advance, float duration) noexcept {
    if (advance == 0.0f) {
        return false;
    }
    if (duration <= 0.0f) { // nothing to loop over
        const float start = time - advance;
        return advance > 0.0f ? (moment > start && moment <= time) : (moment >= time && moment < start);
    }
    if (std::abs(advance) >= duration) {
        return true;
    }
    if (advance > 0.0f) {
        const float start = time - advance; // may be negative: the crossing wrapped
        return start >= 0.0f ? (moment > start && moment <= time) : (moment > start + duration || moment <= time);
    }
    const float start = time - advance; // > time; may exceed the duration
    return start <= duration ? (moment >= time && moment < start) : (moment >= time || moment < start - duration);
}

} // namespace

Character::Character(const Skeleton& skeleton, CharacterOptions options)
    : skeleton_(&skeleton)
    , options_(std::move(options))
    , inertia_(skeleton)
    , goals_(skeleton)
    , pose_(skeleton)
    , layer_pose_(skeleton)
    , rest_pose_(skeleton) {
    if (!options_.root_motion_joint.empty()) {
        root_joint_ = skeleton.find_joint(options_.root_motion_joint);
        BYTEE_ANIM_ASSERT(root_joint_.has_value(), "root motion joint '{}' is not in the skeleton",
                          options_.root_motion_joint);
    }
    events_.reserve(k_max_events);
}

Result<void> Character::play(const Program& program) {
    if (!program.is_for(*skeleton_)) {
        return make_error(ErrorCode::InvalidArgument, "play: the program was compiled for another skeleton");
    }
    state_.emplace(program);
    clip_weights_.assign(program.clip_count(), 0.0f);
    switched_ = true;
    return {};
}

Result<void> Character::play(const Clip& clip) {
    const auto cached = std::ranges::find(clip_programs_, &clip, &ClipProgram::clip);
    if (cached != clip_programs_.end()) {
        return play(*cached->program);
    }
    MotionBuilder builder{*skeleton_};
    Result<Program> compiled = builder.compile(builder.clip(clip));
    if (!compiled) {
        return std::unexpected{std::move(compiled.error())};
    }
    clip_programs_.push_back({.clip = &clip, .program = std::make_unique<Program>(*std::move(compiled))});
    return play(*clip_programs_.back().program);
}

bool Character::set(std::string_view param, float value) noexcept {
    bool found = state_ && state_->set(param, value);
    for (Layer& layer : layers_) {
        found = layer.state->set(param, value) || found;
    }
    return found;
}

Character::Character(Character&&) noexcept = default;
Character& Character::operator=(Character&&) noexcept = default;
Character::~Character() = default;

Result<LayerId> Character::add_layer(std::string name, const Program& program, LayerOptions options) {
    if (!program.is_for(*skeleton_)) {
        return make_error(ErrorCode::InvalidArgument, "layer '{}': the program was compiled for another skeleton",
                          name);
    }
    if (!options.mask.empty()) {
        if (const std::optional<std::string> problem = detail::invalid_mask(options.mask, skeleton_->joint_count())) {
            return make_error(ErrorCode::InvalidArgument, "layer '{}': mask {}", name, *problem);
        }
    }
    if (!detail::is_unit_interval(options.weight)) {
        return make_error(ErrorCode::InvalidArgument, "layer '{}': weight {} is outside [0, 1]", name, options.weight);
    }
    layers_.push_back({std::move(name), std::make_unique<ProgramState>(program), std::move(options)});
    return LayerId{static_cast<std::uint32_t>(layers_.size() - 1)};
}

std::optional<LayerId> Character::find_layer(std::string_view name) const noexcept {
    const auto found = std::ranges::find(layers_, name, &Layer::name);
    if (found == layers_.end()) {
        return std::nullopt;
    }
    return LayerId{static_cast<std::uint32_t>(found - layers_.begin())};
}

Character::Layer& Character::layer(LayerId id) noexcept {
    BYTEE_ANIM_ASSERT(id.is_valid() && id.index() < layers_.size(), "layer {} out of range [0, {})",
                      id.is_valid() ? id.index() : 0u, layers_.size());
    return layers_[id.index()];
}

void Character::set_layer_weight(LayerId id, float weight) noexcept {
    layer(id).options.weight = weight;
}

ProgramState& Character::layer_state(LayerId id) noexcept {
    return *layer(id).state;
}

void Character::update(float seconds) noexcept {
    const float clip_seconds = seconds * playback_rate_;
    events_.clear();
    root_motion_ = {};
    update_base(clip_seconds);
    update_layers(clip_seconds);
    extract_root_motion();
    // play() switches at once; the jump fades.
    if (switched_) {
        inertia_.transition(pose_, options_.halflife);
        switched_ = false;
    }
    inertia_.update(pose_, seconds);
    goals_.apply(pose_, seconds);
}

void Character::update_base(float clip_seconds) noexcept {
    if (!state_) {
        pose_.reset_to_rest(*skeleton_);
        return;
    }
    state_->update(clip_seconds);
    state_->evaluate(pose_);
    if (root_joint_) {
        const JointDelta delta = state_->joint_delta(*root_joint_);
        root_motion_ = {delta.translation, delta.rotation};
    }
    collect_events();
}

// Layers, in order: blend toward them or add their difference from the rest pose.
void Character::update_layers(float clip_seconds) noexcept {
    for (Layer& layer : layers_) {
        const float weight = math::saturate(layer.options.weight);
        layer.state->update(clip_seconds);
        if (weight <= 0.0f) {
            continue;
        }
        layer.state->evaluate(layer_pose_);
        if (layer.options.additive) {
            add_pose_delta(pose_, layer_pose_, rest_pose_, weight, layer.options.mask, pose_);
        } else {
            blend_poses(pose_, layer_pose_, weight, layer.options.mask, pose_);
        }
    }
}

// Root motion leaves the pose: the game moves the character.
void Character::extract_root_motion() noexcept {
    if (!root_joint_ || !options_.extract_root_motion) {
        return;
    }
    math::Vec3& translation = pose_.translations()[*root_joint_];
    const math::Vec3 rest = skeleton_->rest_pose()[*root_joint_].translation;
    translation.x = rest.x;
    translation.z = rest.z;
}

math::Vec3 Character::extracted_motion() const noexcept {
    if (!root_joint_ || !options_.extract_root_motion) {
        return {};
    }
    math::Vec3 motion{root_motion_.translation.x, 0.0f, root_motion_.translation.z}; // as extract_root_motion() does
    for (JointIndex joint = skeleton_->parent(*root_joint_); joint != k_no_parent; joint = skeleton_->parent(joint)) {
        motion = math::transform_vector(pose_.local(joint), motion);
    }
    return motion;
}

// Events come from the clips above the weight threshold, or from the heaviest clip when none is (no double footsteps
// in a 50/50 blend).
void Character::collect_events() noexcept {
    state_->clip_weights(clip_weights_);
    const auto heaviest = std::ranges::max_element(clip_weights_);
    if (heaviest == clip_weights_.end()) {
        return;
    }
    const auto heaviest_slot = static_cast<std::size_t>(heaviest - clip_weights_.begin());
    const float threshold = options_.event_weight_threshold;
    const bool any_above = *heaviest > threshold;
    for (std::size_t slot = 0; slot < clip_weights_.size(); ++slot) {
        const float weight = clip_weights_[slot];
        if (any_above ? weight > threshold : (slot == heaviest_slot && weight > 0.0f)) {
            collect_clip_events(slot, weight);
        }
    }
}

void Character::collect_clip_events(std::size_t slot, float weight) noexcept {
    const Clip& clip = state_->program().clip(slot);
    const float time = state_->clip_time(slot);
    const float advance = state_->clip_advance(slot);
    // Clamped clips simply stop advancing at their ends, so every clip crosses its moments as if looping.
    const auto was_crossed = [&](float moment) { return crossed(moment, time, advance, clip.duration()); };
    for (const ClipEvent& event : clip.events()) {
        if (was_crossed(event.time)) {
            report({.what = ClipEventCrossed{event.name}, .clip = &clip, .weight = weight});
        }
    }
    for (const Contact& contact : clip.contacts()) {
        if (was_crossed(contact.start)) {
            report({.what = ContactBegan{contact.joint}, .clip = &clip, .weight = weight});
        }
        if (was_crossed(contact.end)) {
            report({.what = ContactEnded{contact.joint}, .clip = &clip, .weight = weight});
        }
    }
}

void Character::report(const CharacterEvent& event) noexcept {
    if (events_.size() < k_max_events) {
        events_.push_back(event);
    }
}

} // namespace bytee::anim
