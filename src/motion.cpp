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
                .inputs = {a.node_, b.node_},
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

Motion MotionBuilder::blend_space(Param param, std::span<const BlendSample> samples, BlendSpaceOptions options) {
    std::vector<math::Vec2> positions;
    std::vector<Motion> motions;
    for (const BlendSample& sample : samples) {
        positions.push_back({sample.position, 0.0f});
        motions.push_back(sample.motion);
    }
    return add_blend_space(param, std::nullopt, positions, motions, options);
}

Motion MotionBuilder::blend_space(Param x, Param y, std::span<const BlendSample2D> samples, BlendSpaceOptions options) {
    std::vector<math::Vec2> positions;
    std::vector<Motion> motions;
    for (const BlendSample2D& sample : samples) {
        positions.push_back(sample.position);
        motions.push_back(sample.motion);
    }
    return add_blend_space(x, y, positions, motions, options);
}

Motion MotionBuilder::add_blend_space(Param x, std::optional<Param> y, std::span<const math::Vec2> positions,
                                      std::span<const Motion> motions, BlendSpaceOptions options) {
    detail::MotionNode node{.kind = detail::MotionKind::BlendSpace,
                            .blend_space = static_cast<std::uint32_t>(blend_spaces_.size())};
    for (const Motion motion : motions) {
        BYTEE_ANIM_ASSERT(owns(motion), "blend_space: motions of another builder");
        node.inputs.push_back(motion.node_);
    }
    if (positions.empty()) {
        fail(make_error(ErrorCode::InvalidArgument, "blend space without samples").error());
        node.inputs.push_back(node_of(rest())); // keeps the node evaluable; compile() reports the error
        blend_spaces_.push_back({.param_x = x.index, .positions = {math::Vec2{}}});
        return add(node);
    }
    if (positions.size() > k_max_blend_samples) {
        fail(make_error(ErrorCode::InvalidArgument, "blend space with {} samples, more than {}", positions.size(),
                        k_max_blend_samples)
                 .error());
    }
    if (x.index >= param_names_.size() || (y && y->index >= param_names_.size())) {
        fail(make_error(ErrorCode::InvalidArgument, "blend space uses an unknown parameter").error());
    }
    for (std::size_t i = 0; i < positions.size(); ++i) {
        if (!std::isfinite(positions[i].x) || !std::isfinite(positions[i].y)) {
            fail(make_error(ErrorCode::InvalidArgument, "blend space sample {} has an invalid position", i).error());
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (positions[i] == positions[j]) {
                fail(make_error(ErrorCode::InvalidArgument, "blend space samples {} and {} share a position", j, i)
                         .error());
            }
        }
    }
    blend_spaces_.push_back({.param_x = x.index,
                             .param_y = y ? y->index : k_none,
                             .positions = {positions.begin(), positions.end()},
                             .sync = options.sync});
    return add(node);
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
    // emitted once per use; nodes only refer to earlier nodes, so the graph has no cycles. A blend space emits
    // BlendSpaceBegin (computes its weights) before its samples and a SkipIfZero before each sample, which jumps
    // over the sample's code when its weight is zero.
    constexpr std::size_t k_no_skip = static_cast<std::size_t>(-1);
    struct Frame {
        std::uint32_t node;
        std::size_t next_input = 0;
        std::size_t pending_skip = k_no_skip; // SkipIfZero waiting for the end of the current input
        bool begun = false;
        std::uint32_t space = 0; // blend spaces: this use's entry in program.blend_spaces_
    };
    std::vector<Frame> frames{{.node = node_of(output)}};
    std::size_t depth = 0;
    while (!frames.empty()) {
        const std::size_t f = frames.size() - 1;
        const detail::MotionNode& node = nodes_[frames[f].node];
        const bool is_space = node.kind == detail::MotionKind::BlendSpace;
        if (is_space && !frames[f].begun) {
            // Each use of a blend space gets its own entry (weights, sync state).
            frames[f].begun = true;
            frames[f].space = static_cast<std::uint32_t>(program.blend_spaces_.size());
            program.blend_spaces_.push_back(blend_spaces_[node.blend_space]);
            program.blend_spaces_.back().sample_clip_slots.assign(node.inputs.size(), 0xFFFFFFFFu);
            program.code_.push_back({.op = detail::OpCode::BlendSpaceBegin, .slot = frames[f].space});
        }
        if (frames[f].pending_skip != k_no_skip) { // the previous input is complete: jump here when skipped
            program.code_[frames[f].pending_skip].jump = static_cast<std::uint32_t>(program.code_.size());
            frames[f].pending_skip = k_no_skip;
        }
        if (frames[f].next_input < node.inputs.size()) {
            const std::size_t input = frames[f].next_input++;
            if (is_space) {
                frames[f].pending_skip = program.code_.size();
                program.code_.push_back({.op = detail::OpCode::SkipIfZero,
                                         .slot = frames[f].space,
                                         .sample = static_cast<std::uint32_t>(input)});
            }
            frames.push_back({.node = node.inputs[input]});
            continue;
        }
        const std::uint32_t space = frames[f].space;
        frames.pop_back();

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
            // A direct sample of a synced blend space: the space drives this clip's time.
            if (!frames.empty() && nodes_[frames.back().node].kind == detail::MotionKind::BlendSpace) {
                detail::BlendSpaceDesc& parent = program.blend_spaces_[frames.back().space];
                if (parent.sync) {
                    parent.sample_clip_slots[frames.back().next_input - 1] = instruction.slot;
                    program.clip_slots_.back().synced = true;
                }
            }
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
        case detail::MotionKind::BlendSpace:
            instruction.op = detail::OpCode::BlendSpace;
            instruction.slot = space;
            depth -= node.inputs.size() - 1;
            break;
        }
        program.stack_depth_ = std::max(program.stack_depth_, depth);
        program.code_.push_back(instruction);
    }

    std::size_t weight_offset = 0;
    for (const detail::BlendSpaceDesc& entry : program.blend_spaces_) {
        program.blend_space_offsets_.push_back(static_cast<std::uint32_t>(weight_offset));
        weight_offset += entry.positions.size();
    }
    program.blend_space_weight_count_ = weight_offset;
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
