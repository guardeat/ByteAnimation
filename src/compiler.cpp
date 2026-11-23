#include "compiler.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace bytee::anim::detail {

namespace {

// The motions `node` combines, in the order they are evaluated.
struct Inputs {
    std::array<NodeId, 3> fixed{}; // blend, additive
    std::size_t fixed_count = 0;
    const BlendSpaceNode* space = nullptr;

    [[nodiscard]] std::size_t size() const noexcept { return space != nullptr ? space->samples.size() : fixed_count; }
    [[nodiscard]] NodeId operator[](std::size_t index) const noexcept {
        return space != nullptr ? space->samples[index].motion : fixed[index];
    }
};

// Post-order emission with an explicit stack (deep motions must not overflow the call stack). Every node is emitted
// once per use. A blend space emits BlendSpaceBeginOp (computes its weights) before its samples and a SkipIfZeroOp
// before each sample, which jumps over the sample's code when its weight is zero.
class Emitter {
private:
    struct Frame {
        NodeId node = 0;
        std::size_t next_input = 0;
        std::optional<std::uint32_t> space;      // blend spaces: this use's entry in ProgramData::blend_spaces
        std::optional<std::size_t> pending_skip; // the SkipIfZeroOp waiting for the end of the current sample
    };

    const MotionGraph& graph_;
    ProgramData& program_;
    std::vector<Frame> frames_;
    std::size_t depth_ = 0; // stack entries after the code emitted so far

public:
    Emitter(const MotionGraph& graph, ProgramData& program) noexcept
        : graph_(graph)
        , program_(program) {}

    void emit(NodeId output) {
        frames_.push_back({.node = output});
        while (!frames_.empty()) {
            Frame& frame = frames_.back();
            const MotionNode& node = graph_.nodes[frame.node];
            if (const auto* space = std::get_if<BlendSpaceNode>(&node); space != nullptr && !frame.space) {
                frame.space = begin_blend_space(*space);
            }
            if (frame.pending_skip) { // the previous sample is complete: a skip jumps here
                end_skip(*std::exchange(frame.pending_skip, std::nullopt));
            }
            const Inputs inputs = inputs_of(node);
            if (frame.next_input < inputs.size()) {
                const std::size_t index = frame.next_input++;
                if (frame.space) {
                    frame.pending_skip = begin_skip(*frame.space, index);
                }
                frames_.push_back({.node = inputs[index]}); // invalidates `frame`
                continue;
            }
            const Frame finished = frame;
            frames_.pop_back();
            std::visit([&](const auto& typed) { finish(typed, finished); }, node);
        }
    }

private:
    [[nodiscard]] static Inputs inputs_of(const MotionNode& node) noexcept {
        if (const auto* blend = std::get_if<BlendNode>(&node)) {
            return {.fixed = {blend->a, blend->b}, .fixed_count = 2};
        }
        if (const auto* additive = std::get_if<AdditiveNode>(&node)) {
            return {.fixed = {additive->base, additive->layer, additive->reference}, .fixed_count = 3};
        }
        return {.space = std::get_if<BlendSpaceNode>(&node)}; // rest and clip nodes: none
    }

    void finish(const RestNode&, const Frame&) { append(RestOp{}, 0); }

    void finish(const ClipNode& node, const Frame&) {
        const auto slot = static_cast<std::uint32_t>(program_.clip_slots.size());
        program_.clip_slots.push_back({.clip = node.clip, .options = node.options});
        follow_synced_parent(slot);
        append(ClipOp{slot}, 0);
    }

    void finish(const BlendNode& node, const Frame&) { append(BlendOp{node.weight, node.mask}, 2); }

    void finish(const AdditiveNode& node, const Frame&) { append(AdditiveOp{node.weight, node.mask}, 3); }

    void finish(const BlendSpaceNode& node, const Frame& frame) {
        append(BlendSpaceOp{*frame.space}, node.samples.size());
    }

    // Appends an instruction that pops `inputs` stack entries and pushes its result.
    void append(Instruction instruction, std::size_t inputs) {
        depth_ = depth_ + 1 - inputs;
        program_.stack_depth = std::max(program_.stack_depth, depth_);
        program_.code.push_back(std::move(instruction));
    }

    // Each use of a blend space gets its own entry (weights, sync state).
    [[nodiscard]] std::uint32_t begin_blend_space(const BlendSpaceNode& node) {
        const auto index = static_cast<std::uint32_t>(program_.blend_spaces.size());
        BlendSpace space{.x = node.x, .y = node.y, .sync = node.sync};
        for (const BlendSpaceNode::Sample& sample : node.samples) {
            space.samples.push_back({.position = sample.position});
        }
        program_.blend_spaces.push_back(std::move(space));
        program_.code.emplace_back(BlendSpaceBeginOp{index});
        return index;
    }

    [[nodiscard]] std::size_t begin_skip(std::uint32_t space, std::size_t sample) {
        const auto first_slot = static_cast<std::uint32_t>(program_.clip_slots.size());
        program_.code.emplace_back(
            SkipIfZeroOp{.space = space, .sample = static_cast<std::uint32_t>(sample), .clips = {.first = first_slot}});
        return program_.code.size() - 1;
    }

    void end_skip(std::size_t instruction) {
        auto* skip = std::get_if<SkipIfZeroOp>(&program_.code[instruction]);
        skip->jump = static_cast<std::uint32_t>(program_.code.size());
        skip->clips.end = static_cast<std::uint32_t>(program_.clip_slots.size());
    }

    // A direct sample of a synced blend space: the space drives this clip's time.
    void follow_synced_parent(std::uint32_t slot) {
        if (frames_.empty() || !frames_.back().space) {
            return;
        }
        const Frame& parent = frames_.back();
        BlendSpace& space = program_.blend_spaces[*parent.space];
        if (space.sync) {
            space.samples[parent.next_input - 1].synced_slot = slot;
            program_.clip_slots[slot].synced = true;
        }
    }
};

} // namespace

ProgramData compile_motion(const Skeleton& skeleton, const MotionGraph& graph, NodeId output) {
    ProgramData program{.skeleton = &skeleton, .masks = graph.masks, .params = graph.params};
    Emitter{graph, program}.emit(output);
    std::uint32_t first_weight = 0;
    for (BlendSpace& space : program.blend_spaces) {
        space.first_weight = first_weight;
        first_weight += static_cast<std::uint32_t>(space.samples.size());
    }
    program.blend_weight_count = first_weight;
    return program;
}

} // namespace bytee::anim::detail
