#pragma once

// MotionGraph: what a MotionBuilder records. Nodes only refer to earlier nodes, so the graph has no cycles; a node
// used twice is compiled twice (each use gets its own clip slots and blend space entries).

#include "program_data.hpp"

#include <bytee/anim/clip.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/motion.hpp>
#include <bytee/math/vec.hpp>

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

namespace bytee::anim::detail {

using NodeId = std::uint32_t; // position in MotionGraph::nodes

struct RestNode {};

struct ClipNode {
    const Clip* clip = nullptr;
    ClipOptions options;
};

struct BlendNode {
    NodeId a = 0;
    NodeId b = 0;
    Weight weight;
    std::optional<MaskId> mask;
};

struct AdditiveNode {
    NodeId base = 0;
    NodeId layer = 0;
    NodeId reference = 0;
    Weight weight;
    std::optional<MaskId> mask;
};

struct BlendSpaceNode {
    struct Sample {
        math::Vec2 position;
        NodeId motion = 0;
    };

    ParamId x;
    std::optional<ParamId> y; // none: 1D
    std::vector<Sample> samples;
    bool sync = false;
};

using MotionNode = std::variant<RestNode, ClipNode, BlendNode, AdditiveNode, BlendSpaceNode>;

struct MotionGraph {
    std::vector<MotionNode> nodes;
    std::vector<ParamInfo> params;
    std::vector<MaskWeights> masks;
};

} // namespace bytee::anim::detail
