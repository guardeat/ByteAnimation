#include <bytee/anim/motion.hpp>
#include <bytee/anim/program.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::anim {

namespace {

constexpr std::uint16_t k_none = 0xFFFF;

} // namespace

MotionBuilder::MotionBuilder(const Skeleton& skeleton)
    : skeleton_(&skeleton) {}

void MotionBuilder::fail(Error error) {
    if (!error_) {
        error_ = std::move(error);
    }
}

Param MotionBuilder::param(std::string name, float initial) {
    if (std::ranges::find(param_names_, name) != param_names_.end()) {
        fail(make_error(ErrorCode::InvalidArgument, "duplicate parameter '{}'", name).error());
    } else if (param_names_.size() >= k_none) {
        fail(make_error(ErrorCode::InvalidArgument, "too many parameters").error());
        return {};
    }
    param_names_.push_back(std::move(name));
    param_defaults_.push_back(initial);
    return Param{static_cast<std::uint16_t>(param_names_.size() - 1)};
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
    } else if (std::ranges::any_of(weights, [](float w) { return !(w >= 0.0f && w <= 1.0f); })) {
        fail(make_error(ErrorCode::InvalidArgument, "mask weights must be in [0, 1]").error());
    }
    if (masks_.size() >= k_none) {
        fail(make_error(ErrorCode::InvalidArgument, "too many masks").error());
        return {};
    }
    std::vector<float> stored(skeleton_->joint_count(), 0.0f);
    std::copy_n(weights.begin(), std::min(weights.size(), stored.size()), stored.begin());
    masks_.push_back(std::move(stored));
    return Mask{static_cast<std::uint16_t>(masks_.size() - 1)};
}

Motion MotionBuilder::add(const detail::MotionNode& node) {
    nodes_.push_back(node);
    return Motion{this, static_cast<std::uint32_t>(nodes_.size() - 1)};
}

bool MotionBuilder::check_weight(const Weight& weight, std::string_view where) {
    if (weight.param) {
        if (weight.param->index >= param_names_.size()) {
            fail(make_error(ErrorCode::InvalidArgument, "{} weight uses an unknown parameter", where).error());
            return false;
        }
    } else if (!(weight.constant >= 0.0f && weight.constant <= 1.0f)) {
        fail(make_error(ErrorCode::InvalidArgument, "{} weight {} is outside [0, 1]", where, weight.constant).error());
        return false;
    }
    return true;
}

bool MotionBuilder::check_mask(std::optional<Mask> mask, std::string_view where) {
    if (mask && mask->index >= masks_.size()) {
        fail(make_error(ErrorCode::InvalidArgument, "{} uses an unknown mask", where).error());
        return false;
    }
    return true;
}

Motion MotionBuilder::rest() {
    return add({.kind = detail::MotionKind::Rest});
}

Motion MotionBuilder::clip(const Clip& clip, ClipOptions options) {
    if (clip.skeleton_fingerprint() != skeleton_->fingerprint() || clip.joint_count() != skeleton_->joint_count()) {
        fail(make_error(ErrorCode::InvalidArgument, "clip '{}' was built for another skeleton", clip.name()).error());
    } else if (!std::isfinite(options.speed) || !std::isfinite(options.start_time)) {
        fail(make_error(ErrorCode::InvalidArgument, "clip '{}' has invalid options", clip.name()).error());
    }
    const auto index = static_cast<std::uint32_t>(clips_.size());
    clips_.push_back(&clip);
    return add({.kind = detail::MotionKind::Clip, .clip = index, .clip_options = options});
}

Motion MotionBuilder::blend(Motion a, Motion b, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(owns(a) && owns(b), "blend: motions of another builder");
    static_cast<void>(check_weight(weight, "blend"));
    static_cast<void>(check_mask(mask, "blend"));
    return add({.kind = detail::MotionKind::Blend,
                .inputs = {a.node_, b.node_, 0},
                .weight = weight.param ? 0.0f : weight.constant,
                .weight_param = weight.param ? weight.param->index : k_none,
                .mask = mask ? mask->index : k_none});
}

Motion MotionBuilder::additive(Motion base, Motion layer, Weight weight, std::optional<Mask> mask) {
    return additive(base, layer, rest(), weight, mask);
}

Motion MotionBuilder::additive(Motion base, Motion layer, Motion reference, Weight weight, std::optional<Mask> mask) {
    BYTEE_ANIM_ASSERT(owns(base) && owns(layer) && owns(reference), "additive: motions of another builder");
    static_cast<void>(check_weight(weight, "additive"));
    static_cast<void>(check_mask(mask, "additive"));
    return add({.kind = detail::MotionKind::Additive,
                .inputs = {base.node_, layer.node_, reference.node_},
                .weight = weight.param ? 0.0f : weight.constant,
                .weight_param = weight.param ? weight.param->index : k_none,
                .mask = mask ? mask->index : k_none});
}

Result<Program> MotionBuilder::compile(Motion output) const {
    if (error_) {
        return std::unexpected{*error_};
    }
    if (!owns(output)) {
        return make_error(ErrorCode::InvalidArgument, "compile: the motion belongs to another builder");
    }

    Program program;
    program.skeleton_ = skeleton_;
    program.masks_ = masks_;
    program.param_names_ = param_names_;
    program.param_defaults_ = param_defaults_;

    // Post-order emission with an explicit stack (deep motions must not overflow the call stack). Every node is
    // emitted once per use; nodes only refer to earlier nodes, so the graph has no cycles.
    struct Visit {
        std::uint32_t node;
        bool inputs_done;
    };
    std::vector<Visit> visits{{node_of(output), false}};
    std::size_t depth = 0;
    while (!visits.empty()) {
        const Visit visit = visits.back();
        visits.pop_back();
        const detail::MotionNode& node = nodes_[visit.node];
        const std::size_t input_count = node.kind == detail::MotionKind::Blend      ? 2
                                        : node.kind == detail::MotionKind::Additive ? 3
                                                                                    : 0;
        if (!visit.inputs_done && input_count > 0) {
            visits.push_back({visit.node, true});
            for (std::size_t i = input_count; i-- > 0;) { // reversed: the first input is emitted first
                visits.push_back({node.inputs[i], false});
            }
            continue;
        }
        detail::Instruction instruction{.mask = node.mask, .weight_param = node.weight_param, .weight = node.weight};
        switch (node.kind) {
        case detail::MotionKind::Rest:
            instruction.op = detail::OpCode::Rest;
            ++depth;
            break;
        case detail::MotionKind::Clip:
            instruction.op = detail::OpCode::Clip;
            instruction.slot = static_cast<std::uint32_t>(program.clip_slots_.size());
            program.clip_slots_.push_back({clips_[node.clip], node.clip_options});
            ++depth;
            break;
        case detail::MotionKind::Blend:
            instruction.op = detail::OpCode::Blend;
            --depth;
            break;
        case detail::MotionKind::Additive:
            instruction.op = detail::OpCode::Additive;
            depth -= 2;
            break;
        }
        program.stack_depth_ = std::max(program.stack_depth_, depth);
        program.code_.push_back(instruction);
    }
    return program;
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
