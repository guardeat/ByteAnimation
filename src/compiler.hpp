#pragma once

// The motion compiler: a MotionGraph node -> the data of a Program.

#include "motion_graph.hpp"
#include "program_data.hpp"

#include <bytee/anim/skeleton.hpp>

namespace bytee::anim::detail {

// Compiles `output` (a node of `graph`, which the builder has validated) for `skeleton`.
[[nodiscard]] ProgramData compile_motion(const Skeleton& skeleton, const MotionGraph& graph, NodeId output);

} // namespace bytee::anim::detail
