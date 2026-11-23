#include "compiler.hpp"
#include "motion_graph.hpp"

#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <utility>
#include <vector>

namespace bytee::anim {

namespace {

[[nodiscard]] bool is_unit_interval(float value) noexcept {
    return value >= 0.0f && value <= 1.0f; // false for NaN
}

} // namespace

MotionBuilder::MotionBuilder(const Skeleton& skeleton)
    : skeleton_(&skeleton)
    , graph_(std::make_unique<detail::MotionGraph>()) {}

MotionBuilder::~MotionBuilder() = default;

void MotionBuilder::fail(Error error) {
    if (!error_) {
        error_ = std::move(error);
    }
}

Param MotionBuilder::param(std::string name, float initial) {
    if (std::ranges::find(graph_->params, name, &detail::ParamInfo::name) != graph_->params.end()) {
        fail(make_error(ErrorCode::InvalidArgument, "duplicate parameter '{}'", name).error());
    }
    graph_->params.push_back({.name = std::move(name), .initial = initial});
    return Param{static_cast<std::uint32_t>(graph_->params.size() - 1)};
}

Mask MotionBuilder::subtree_mask(std::string_view joint, float weight) {
    std::vector<float> weights(skeleton_->joint_count(), 0.0f);
    const std::optional<JointIndex> root = skeleton_->find_joint(joint);
    if (!root) {
        fail(make_error(ErrorCode::InvalidArgument, "mask for unknown joint '{}'", joint).error());
    } else {
        // Parents come first: a joint is in the subtree when its parent is (or it is the root itself).
        for (std::size_t i = *root; i < weights.size(); ++i) {
            const JointIndex parent = skeleton_->parent(static_cast<JointIndex>(i));
            if (i == *root || (parent != k_no_parent && parent >= *root && weights[parent] > 0.0f)) {
                weights[i] = 1.0f;
            }
        }
        for (float& value : weights) {
            value *= weight;
        }
    }
    return mask(weights);
}

Mask MotionBuilder::mask(std::span<const float> weights) {
    if (weights.size() != skeleton_->joint_count()) {
        fail(make_error(ErrorCode::InvalidArgument, "mask has {} weights, the skeleton {} joints", weights.size(),
                        skeleton_->joint_count())
                 .error());
    } else if (!std::ranges::all_of(weights, is_unit_interval)) {
        fail(make_error(ErrorCode::InvalidArgument, "mask weights must be in [0, 1]").error());
    }
    detail::MaskWeights stored{.weights = std::vector<float>(skeleton_->joint_count(), 0.0f)};
    std::copy_n(weights.begin(), std::min(weights.size(), stored.weights.size()), stored.weights.begin());
    stored.largest = stored.weights.empty() ? 0.0f : std::ranges::max(stored.weights);
    graph_->masks.push_back(std::move(stored));
    return Mask{static_cast<std::uint32_t>(graph_->masks.size() - 1)};
}

void MotionBuilder::check_param(Param param, std::string_view where) {
    if (!param.is_valid() || param.index() >= graph_->params.size()) {
        fail(make_error(ErrorCode::InvalidArgument, "{} uses an unknown parameter", where).error());
    }
}

void MotionBuilder::check_weight(const Weight& weight, std::string_view where) {
    if (const std::optional<Param> param = weight.param()) {
        check_param(*param, std::format("{} weight", where));
    } else if (!is_unit_interval(weight.constant())) {
        fail(
            make_error(ErrorCode::InvalidArgument, "{} weight {} is outside [0, 1]", where, weight.constant()).error());
    }
}

void MotionBuilder::check_mask(std::optional<Mask> mask, std::string_view where) {
    if (mask && (!mask->is_valid() || mask->index() >= graph_->masks.size())) {
        fail(make_error(ErrorCode::InvalidArgument, "{} uses an unknown mask", where).error());
    }
}

Motion MotionBuilder::added() {
    return Motion{this, static_cast<std::uint32_t>(graph_->nodes.size() - 1)};
}

Motion MotionBuilder::rest() {
    graph_->nodes.emplace_back(detail::RestNode{});
    return added();
}

Motion MotionBuilder::clip(const Clip& clip, ClipOptions options) {
    if (clip.skeleton_fingerprint() != skeleton_->fingerprint() || clip.joint_count() != skeleton_->joint_count()) {
        fail(make_error(ErrorCode::InvalidArgument, "clip '{}' was built for another skeleton", clip.name()).error());
    } else if (!std::isfinite(options.speed) || !std::isfinite(options.start_time)) {
        fail(make_error(ErrorCode::InvalidArgument, "clip '{}' has invalid options", clip.name()).error());
    }
    graph_->nodes.emplace_back(detail::ClipNode{.clip = &clip, .options = options});
    return added();
}

Motion MotionBuilder::blend(Motion a, Motion b, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(owns(a) && owns(b), "blend: motions of another builder");
    check_weight(weight, "blend");
    check_mask(mask, "blend");
    graph_->nodes.emplace_back(detail::BlendNode{.a = a.node_, .b = b.node_, .weight = weight, .mask = mask});
    return added();
}

Motion MotionBuilder::additive(Motion base, Motion layer, Weight weight, std::optional<Mask> mask) {
    return additive(base, layer, rest(), weight, mask);
}

Motion MotionBuilder::additive(Motion base, Motion layer, Motion reference, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(owns(base) && owns(layer) && owns(reference), "additive: motions of another builder");
    check_weight(weight, "additive");
    check_mask(mask, "additive");
    graph_->nodes.emplace_back(detail::AdditiveNode{
        .base = base.node_, .layer = layer.node_, .reference = reference.node_, .weight = weight, .mask = mask});
    return added();
}

Motion MotionBuilder::blend_space(Param param, std::span<const BlendSample> samples, BlendSpaceOptions options) {
    std::vector<BlendSample2D> on_a_line;
    for (const BlendSample& sample : samples) {
        on_a_line.push_back({.position = {sample.position, 0.0f}, .motion = sample.motion});
    }
    return add_blend_space(param, std::nullopt, on_a_line, options);
}

Motion MotionBuilder::blend_space(Param x, Param y, std::span<const BlendSample2D> samples, BlendSpaceOptions options) {
    return add_blend_space(x, y, samples, options);
}

Motion MotionBuilder::add_blend_space(Param x, std::optional<Param> y, std::span<const BlendSample2D> samples,
                                      BlendSpaceOptions options) {
    if (samples.empty()) {
        fail(make_error(ErrorCode::InvalidArgument, "blend space without samples").error());
    } else if (samples.size() > k_max_blend_samples) {
        fail(make_error(ErrorCode::InvalidArgument, "blend space with {} samples, more than {}", samples.size(),
                        k_max_blend_samples)
                 .error());
    }
    check_param(x, "blend space");
    if (y) {
        check_param(*y, "blend space");
    }
    detail::BlendSpaceNode node{.x = x, .y = y, .sync = options.sync};
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const math::Vec2 position = samples[i].position;
        BYTEE_ANIM_ASSERT(owns(samples[i].motion), "blend_space: motions of another builder");
        if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
            fail(make_error(ErrorCode::InvalidArgument, "blend space sample {} has an invalid position", i).error());
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (position == samples[j].position) {
                fail(make_error(ErrorCode::InvalidArgument, "blend space samples {} and {} share a position", j, i)
                         .error());
            }
        }
        node.samples.push_back({.position = position, .motion = samples[i].motion.node_});
    }
    graph_->nodes.emplace_back(std::move(node));
    return added();
}

Result<Program> MotionBuilder::compile(Motion output) const {
    if (error_) {
        return std::unexpected{*error_};
    }
    if (!owns(output)) {
        return make_error(ErrorCode::InvalidArgument, "compile: the motion belongs to another builder");
    }
    return Program{
        std::make_unique<const detail::ProgramData>(detail::compile_motion(*skeleton_, *graph_, output.node_))};
}

Motion blend(Motion a, Motion b, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(a.is_valid(), "blend: empty motion");
    return a.builder()->blend(a, b, weight, mask);
}

Motion additive(Motion base, Motion layer, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(base.is_valid(), "additive: empty motion");
    return base.builder()->additive(base, layer, weight, mask);
}

} // namespace bytee::anim
