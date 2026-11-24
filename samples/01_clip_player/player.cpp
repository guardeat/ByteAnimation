#include "player.hpp"

#include <bytee/anim/motion.hpp>
#include <bytee/math/projection.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <format>
#include <span>
#include <string_view>

namespace bytee::samples {

namespace {

constexpr std::size_t k_event_log_size = 6;

// Bone colors (linear RGB): stiffness lerps from limp to holding the pose; a foot in contact is planted.
constexpr math::Vec4 k_limp{0.20f, 0.45f, 1.00f, 1.0f};
constexpr math::Vec4 k_stiff{1.00f, 0.55f, 0.10f, 1.0f};
constexpr math::Vec4 k_planted{0.20f, 0.95f, 0.30f, 1.0f};
constexpr math::Vec4 k_target{1.00f, 0.90f, 0.10f, 1.0f};

// The first joint whose name contains `part`, ignoring case.
std::optional<anim::JointIndex> joint_containing(const anim::Skeleton& skeleton, std::string_view part) {
    const auto lower = [](std::string_view text) {
        std::string result{text};
        std::ranges::transform(result, result.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return result;
    };
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        if (lower(skeleton.name(joint)).find(part) != std::string::npos) {
            return joint;
        }
    }
    return std::nullopt;
}

} // namespace

Player::Player(CharacterModel model)
    : model_(std::move(model))
    , animator_(model_.asset.skeleton)
    , pose_(model_.asset.skeleton)
    , model_matrices_(model_.asset.skeleton.joint_count())
    , joint_matrices_(model_.asset.skins[0].joints.size()) {
    lines_.reserve(2 * model_matrices_.size() + 6);
    rebuild();
    update(0.0f);
    // Frame the bind-time joint positions.
    math::Vec3 low{1e30f, 1e30f, 1e30f};
    math::Vec3 high = -low;
    for (const math::Mat4& joint : model_matrices_) {
        low = math::min(low, joint.columns[3].xyz());
        high = math::max(high, joint.columns[3].xyz());
    }
    size_ = std::max(math::length(high - low), 1e-3f);
    center_ = (low + high) * 0.5f;
    meters_per_unit_ = size_ > 10.0f ? 0.01f : 1.0f; // rigs over 10 units tall are in centimeters
    add_look_goal();
}

void Player::start_ragdoll() {
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    // A human (1.75 m) weighs about 70 kg; smaller and larger characters by volume.
    const float height = size_ * meters_per_unit_;
    const float mass = 70.0f * std::pow(height / 1.75f, 3.0f);
    anim::Result<anim::RagdollDesc> desc =
        anim::make_ragdoll_desc(skeleton, {.meters_per_unit = meters_per_unit_, .total_mass = mass});
    if (!desc) {
        return; // no pelvis: this model cannot become a ragdoll
    }
    auto world = std::make_unique<anim::PhysicsWorld>();
    world->add_ground(0.0f);
    anim::Result<anim::Ragdoll> ragdoll = world->create_ragdoll(skeleton, *desc, {}, pose_);
    if (!ragdoll) {
        return;
    }
    // A push toward the model's side, at the top of the body, so it falls over instead of folding in place.
    const anim::JointIndex top = look_goal_ ? look_joint_ : static_cast<anim::JointIndex>(skeleton.joint_count() - 1);
    ragdoll->add_impulse(top, math::cross(math::axis::y, facing_) * (0.25f * mass));
    world_ = std::move(world);
    ragdoll_.emplace(*std::move(ragdoll));
}

void Player::stop_ragdoll() noexcept {
    ragdoll_.reset(); // before the world it lives in
    world_.reset();
}

// The model's forward in its rest pose, estimated from the skeleton: a head well in front of the body (quadrupeds)
// points forward; otherwise (bipeds) the toes do — the ground-level leaf joints, from their parents. Models that use
// neither get +Z, the usual glTF forward.
math::Vec3 estimate_facing(const anim::Skeleton& skeleton, std::span<const math::Transform> rest,
                           std::optional<anim::JointIndex> head, float size) {
    math::Vec3 centroid;
    float ground = 1e30f;
    for (const math::Transform& joint : rest) {
        centroid += joint.translation / static_cast<float>(rest.size());
        ground = std::min(ground, joint.translation.y);
    }
    if (head) {
        const math::Vec3 ahead = rest[*head].translation - centroid;
        if (math::length(math::Vec2{ahead.x, ahead.z}) > 0.25f * size) {
            return math::normalize(math::Vec3{ahead.x, 0.0f, ahead.z});
        }
    }
    std::vector<bool> has_child(skeleton.joint_count(), false);
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        if (skeleton.parent(joint) != anim::k_no_parent) {
            has_child[skeleton.parent(joint)] = true;
        }
    }
    math::Vec3 toes;
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const anim::JointIndex parent = skeleton.parent(joint);
        if (!has_child[joint] && parent != anim::k_no_parent && rest[joint].translation.y - ground < 0.1f * size) {
            const math::Vec3 toe = rest[joint].translation - rest[parent].translation;
            toes += math::Vec3{toe.x, 0.0f, toe.z};
        }
    }
    return math::normalize_or(toes, math::axis::z, 1e-3f * size);
}

// A look-at goal on the head (or the neck), turning from the model's estimated forward.
void Player::add_look_goal() {
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    std::optional<anim::JointIndex> head = joint_containing(skeleton, "head");
    if (!head) {
        head = joint_containing(skeleton, "neck");
    }
    std::vector<math::Transform> rest(skeleton.joint_count());
    anim::to_model(skeleton, anim::Pose{skeleton}, rest);
    facing_ = estimate_facing(skeleton, rest, head, size_);
    if (!head) {
        return;
    }
    anim::Result<anim::LookAtGoal> goal = anim::look_at_goal(skeleton, skeleton.name(*head), facing_);
    if (goal) {
        goal->target.max_angle = math::radians(75.0f);
        look_joint_ = *head;
        look_goal_ = animator_.add_goal(*std::move(goal));
        animator_.set_goal_enabled(*look_goal_, false);
    }
}

// The target circles the head at its height, starting 60 degrees to the side (so the turn shows at once).
void Player::update_look_goal() {
    if (!look_goal_) {
        return;
    }
    animator_.set_goal_enabled(*look_goal_, controls_.look_at);
    const float angle = math::radians(60.0f) + 0.9f * clock_;
    const math::Vec3 side = math::cross(math::axis::y, facing_);
    const math::Vec3 head = model_matrices_[look_joint_].columns[3].xyz();
    look_target_ = head + (facing_ * std::cos(angle) + side * std::sin(angle)) * (0.6f * size_);
    std::get<anim::LookAtGoal>(animator_.goal(*look_goal_)).target.target = look_target_;
}

const anim::Clip* Player::current_clip() const noexcept {
    return model_.asset.clips.empty() ? nullptr : &model_.asset.clips[clip_];
}

void Player::play(std::size_t clip, std::optional<std::size_t> blend_clip) {
    clip_ = clip;
    blend_clip_ = blend_clip;
    rebuild();
}

void Player::set_sync(bool sync) {
    sync_ = sync;
    rebuild();
}

void Player::set_loop(bool loop) {
    loop_ = loop;
    rebuild();
}

float Player::time() const noexcept {
    return animator_.state() != nullptr ? animator_.state()->clip_time(0) : 0.0f;
}

void Player::set_time(float seconds) noexcept {
    if (anim::ProgramState* state = animator_.state()) {
        state->set_clip_time(0, seconds);
    }
}

float Player::cycle() const noexcept {
    return animator_.state() != nullptr ? animator_.state()->sync_phase(0) : 0.0f;
}

void Player::set_cycle(float cycle) noexcept {
    if (anim::ProgramState* state = animator_.state()) {
        state->set_sync_phase(0, cycle);
    }
}

void Player::update(float seconds) {
    const auto start = std::chrono::steady_clock::now();
    animator_.set_halflife(controls_.smooth_switches ? controls_.halflife : 1e-3f);
    animator_.set_playback_rate(controls_.playing ? controls_.speed : 0.0f);
    animator_.set("blend", controls_.blend_weight);
    update_look_goal();
    animator_.update(seconds);
    pose_ = animator_.pose();
    if (ragdoll_) {
        world_->step(seconds);
        ragdoll_->read_pose(pose_, {}); // parts from the simulation, other joints keep the animation
    }
    for (float& stiffness : pose_.stiffness()) {
        stiffness *= controls_.stiffness_scale;
    }
    anim::to_model_matrices(model_.asset.skeleton, pose_, model_matrices_);
    const anim::GltfSkin& skin = model_.asset.skins[0];
    for (std::size_t j = 0; j < skin.joints.size(); ++j) {
        joint_matrices_[j] = model_matrices_[skin.joints[j]] * skin.inverse_bind_matrices[j];
    }
    const std::chrono::duration<double, std::micro> elapsed = std::chrono::steady_clock::now() - start;
    evaluate_microseconds_ = 0.95 * evaluate_microseconds_ + 0.05 * elapsed.count();

    clock_ += seconds;
    update_event_log();
    update_lines();
}

// The motion: the current clip, optionally blended with a second one by the "blend" parameter; played by the
// animator, which fades from the previous motion.
void Player::rebuild() {
    const std::vector<anim::Clip>& clips = model_.asset.clips;
    if (clips.empty()) {
        return;
    }
    anim::MotionBuilder m{model_.asset.skeleton};
    const anim::ClipOptions options{.wrap = loop_ ? anim::Wrap::Loop : anim::Wrap::Clamp};
    anim::Motion motion = m.clip(clips[clip_], options);
    if (blend_clip_) { // a 1D blend space over the "blend" parameter: the clip at 0, the other clip at 1
        const anim::Param weight = m.param("blend", controls_.blend_weight);
        motion = m.blend_space(weight, {{0.0f, motion}, {1.0f, m.clip(clips[*blend_clip_], options)}}, {.sync = sync_});
    }
    anim::Result<anim::Program> compiled = m.compile(motion);
    if (!compiled) {
        return; // cannot happen with clips imported for this skeleton; the previous motion keeps playing
    }
    auto next = std::make_unique<anim::Program>(*std::move(compiled));
    static_cast<void>(animator_.play(*next)); // same skeleton: cannot fail
    program_ = std::move(next);               // the previous program is no longer referenced
}

// The clip that dominates the pose, and its time (for showing contacts).
std::pair<const anim::Clip*, float> Player::dominant_clip() const noexcept {
    const anim::ProgramState* state = animator_.state();
    if (blend_clip_ && state != nullptr && controls_.blend_weight > 0.5f) {
        return {&model_.asset.clips[*blend_clip_], state->clip_time(1)};
    }
    return {current_clip(), time()};
}

void Player::update_event_log() {
    for (const anim::CharacterEvent& event : animator_.events()) {
        if (event.kind == anim::CharacterEventKind::ContactBegin && event.joint) {
            event_log_.push_back(std::format("{:7.2f} s  {} lands", clock_, model_.asset.skeleton.name(*event.joint)));
        } else if (event.kind == anim::CharacterEventKind::Clip) {
            event_log_.push_back(std::format("{:7.2f} s  event '{}'", clock_, event.name));
        }
    }
    if (event_log_.size() > k_event_log_size) {
        event_log_.erase(event_log_.begin(), event_log_.end() - k_event_log_size);
    }
}

// Bones from each joint to its parent, colored by stiffness: orange holds the pose, blue is limp; a foot's bone is
// green while it is in contact.
void Player::update_lines() {
    const anim::Skeleton& skeleton = model_.asset.skeleton;
    const auto [contact_clip, contact_time] = dominant_clip();
    lines_.clear();
    for (anim::JointIndex joint = 0; joint < skeleton.joint_count(); ++joint) {
        const anim::JointIndex parent = skeleton.parent(joint);
        if (parent == anim::k_no_parent) {
            continue;
        }
        const bool planted = contact_clip != nullptr && contact_clip->in_contact(joint, contact_time);
        const math::Vec4 color = planted ? k_planted : math::lerp(k_limp, k_stiff, pose_.stiffness()[joint]);
        lines_.push_back({model_matrices_[parent].columns[3].xyz(), color});
        lines_.push_back({model_matrices_[joint].columns[3].xyz(), color});
    }
    if (look_goal_ && controls_.look_at) { // the target: a small cross
        const float arm = 0.05f * size_;
        for (const math::Vec3 axis : {math::axis::x, math::axis::y, math::axis::z}) {
            lines_.push_back({look_target_ - axis * arm, k_target});
            lines_.push_back({look_target_ + axis * arm, k_target});
        }
    }
}

void show_player(CharacterPass& pass, const Player& player, const OrbitCamera& camera, float aspect) {
    const float cell = std::exp2(std::round(std::log2(player.size() / 4.0f))); // a power of two, about a quarter
    pass.set_view({.view_projection = math::perspective_reverse_z(0.8f, aspect, player.size() * 0.01f) * camera.view(),
                   .camera_position = camera.position(),
                   .cell_size = cell});
    pass.set_frame(player.joint_matrices(),
                   player.controls().show_skeleton ? player.lines() : std::span<const LineVertex>{},
                   player.controls().show_mesh);
}

} // namespace bytee::samples
