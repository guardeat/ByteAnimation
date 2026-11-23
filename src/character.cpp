#include <bytee/anim/character.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::anim {

namespace {

// True when looping playback from `time - advance` to `time` (time already wrapped) crosses `moment`: forwards in
// (start, time], backwards in [time, start). A full loop or more crosses everything.
[[nodiscard]] bool crossed(float moment, float time, float advance, float duration, Wrap wrap) noexcept {
    if (advance == 0.0f) {
        return false;
    }
    if (wrap == Wrap::Clamp || duration <= 0.0f) {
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
    , pose_(skeleton)
    , layer_pose_(skeleton)
    , rest_pose_(skeleton) {
    if (!options_.root_motion_joint.empty()) {
        root_joint_ = skeleton.find_joint(options_.root_motion_joint);
        BYTEE_ANIM_ASSERT(root_joint_.has_value(), "root motion joint '{}' is not in the skeleton",
                          options_.root_motion_joint);
    }
    events_.reserve(64);
}

Result<void> Character::play(const Program& program) {
    if (program.skeleton().fingerprint() != skeleton_->fingerprint()) {
        return make_error(ErrorCode::InvalidArgument, "play: the program was compiled for another skeleton");
    }
    program_ = &program;
    state_ = std::make_unique<ProgramState>(program);
    clip_weights_.assign(program.clip_count(), 0.0f);
    switched_ = true;
    return {};
}

Result<void> Character::play(const Clip& clip) {
    const auto cached = std::ranges::find(clip_program_sources_, &clip);
    if (cached != clip_program_sources_.end()) {
        return play(*clip_programs_[static_cast<std::size_t>(cached - clip_program_sources_.begin())]);
    }
    MotionBuilder builder{*skeleton_};
    Result<Program> compiled = builder.compile(builder.clip(clip));
    if (!compiled) {
        return std::unexpected{std::move(compiled.error())};
    }
    clip_programs_.push_back(std::make_unique<Program>(*std::move(compiled)));
    clip_program_sources_.push_back(&clip);
    return play(*clip_programs_.back());
}

bool Character::set(std::string_view param, float value) noexcept {
    bool found = state_ != nullptr && state_->set(param, value);
    for (Layer& layer : layers_) {
        found = layer.state->set(param, value) || found;
    }
    return found;
}

Result<Character::LayerId> Character::add_layer(std::string name, const Program& program, LayerOptions options) {
    if (program.skeleton().fingerprint() != skeleton_->fingerprint()) {
        return make_error(ErrorCode::InvalidArgument, "layer '{}': the program was compiled for another skeleton",
                          name);
    }
    if (!options.mask.empty() && options.mask.size() != skeleton_->joint_count()) {
        return make_error(ErrorCode::InvalidArgument, "layer '{}': mask has {} weights, the skeleton {} joints", name,
                          options.mask.size(), skeleton_->joint_count());
    }
    layers_.push_back({std::move(name), &program, std::make_unique<ProgramState>(program), std::move(options)});
    return layers_.size() - 1;
}

void Character::set_layer_weight(LayerId layer, float weight) noexcept {
    BYTEE_ANIM_ASSERT(layer < layers_.size(), "layer {} out of range [0, {})", layer, layers_.size());
    layers_[layer].options.weight = weight;
}

ProgramState& Character::layer_state(LayerId layer) noexcept {
    BYTEE_ANIM_ASSERT(layer < layers_.size(), "layer {} out of range [0, {})", layer, layers_.size());
    return *layers_[layer].state;
}

void Character::update(float seconds) noexcept {
    const float clip_seconds = seconds * playback_rate_;
    events_.clear();
    root_motion_ = {};

    // The base motion.
    if (state_ != nullptr) {
        state_->update(clip_seconds);
        state_->evaluate(pose_);
        if (root_joint_) {
            const JointDelta delta = state_->joint_delta(*root_joint_);
            root_motion_ = {delta.translation, delta.rotation};
        }
        collect_events();
    } else {
        pose_.reset_to_rest(*skeleton_);
    }

    // Layers, in order: blend toward them or add their difference from the rest pose.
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

    // Root motion leaves the pose: the game moves the character.
    if (root_joint_ && options_.extract_root_motion) {
        math::Vec3& translation = pose_.translations()[*root_joint_];
        const math::Vec3 rest = skeleton_->rest_pose()[*root_joint_].translation;
        translation.x = rest.x;
        translation.z = rest.z;
    }

    // play() switches at once; the jump fades.
    if (switched_) {
        inertia_.transition(pose_, options_.halflife);
        switched_ = false;
    }
    inertia_.update(pose_, seconds);
}

void Character::collect_events() {
    const Program& program = *program_;
    state_->clip_weights(clip_weights_);
    const auto heaviest = std::ranges::max_element(clip_weights_);
    const bool any_above = heaviest != clip_weights_.end() && *heaviest > options_.event_weight_threshold;
    for (std::size_t slot = 0; slot < program.clip_count(); ++slot) {
        const float weight = clip_weights_[slot];
        const bool reports =
            any_above ? weight > options_.event_weight_threshold
                      : (heaviest != clip_weights_.end() && &clip_weights_[slot] == &*heaviest && weight > 0.0f);
        if (!reports) {
            continue;
        }
        const Clip& clip = program.clip(slot);
        const float time = state_->clip_time(slot);
        const float advance = state_->clip_advance(slot);
        const Wrap wrap = Wrap::Loop; // clamped clips simply stop advancing at their ends
        for (const ClipEvent& event : clip.events()) {
            if (events_.size() < events_.capacity() && crossed(event.time, time, advance, clip.duration(), wrap)) {
                events_.push_back(
                    {.kind = CharacterEventKind::Clip, .name = event.name, .clip = &clip, .weight = weight});
            }
        }
        for (const Contact& contact : clip.contacts()) {
            if (events_.size() < events_.capacity() && crossed(contact.start, time, advance, clip.duration(), wrap)) {
                events_.push_back({.kind = CharacterEventKind::ContactBegin,
                                   .joint = contact.joint,
                                   .clip = &clip,
                                   .weight = weight});
            }
            if (events_.size() < events_.capacity() && crossed(contact.end, time, advance, clip.duration(), wrap)) {
                events_.push_back(
                    {.kind = CharacterEventKind::ContactEnd, .joint = contact.joint, .clip = &clip, .weight = weight});
            }
        }
    }
}

} // namespace bytee::anim
