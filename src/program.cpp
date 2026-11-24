#include "blend_space_weights.hpp"
#include "program_data.hpp"
#include "program_interpreter.hpp"
#include "program_lanes.hpp"
#include "program_state_data.hpp"

#include <bytee/anim/program.hpp>

#include <algorithm>
#include <utility>

namespace bytee::anim {

Program::Program(std::unique_ptr<const detail::ProgramData> data) noexcept
    : data_(std::move(data)) {}

Program::Program(Program&&) noexcept = default;
Program& Program::operator=(Program&&) noexcept = default;
Program::~Program() = default;

const Skeleton& Program::skeleton() const noexcept {
    return *data_->skeleton;
}

std::size_t Program::param_count() const noexcept {
    return data_->params.size();
}

std::string_view Program::param_name(ParamId param) const noexcept {
    BYTEE_ANIM_ASSERT(param.is_valid() && param.index() < data_->params.size(), "parameter {} out of range [0, {})",
                      param.is_valid() ? param.index() : 0u, data_->params.size());
    return data_->params[param.index()].name;
}

std::optional<ParamId> Program::find_param(std::string_view name) const noexcept {
    const auto found = std::ranges::find(data_->params, name, &detail::ParamInfo::name);
    if (found == data_->params.end()) {
        return std::nullopt;
    }
    return ParamId{static_cast<std::uint32_t>(found - data_->params.begin())};
}

std::size_t Program::clip_count() const noexcept {
    return data_->clip_slots.size();
}

const Clip& Program::clip(std::size_t slot) const noexcept {
    BYTEE_ANIM_ASSERT(slot < data_->clip_slots.size(), "clip slot {} out of range [0, {})", slot,
                      data_->clip_slots.size());
    return *data_->clip_slots[slot].clip;
}

std::size_t Program::blend_space_count() const noexcept {
    return data_->blend_spaces.size();
}

std::size_t Program::instruction_count() const noexcept {
    return data_->code.size();
}

std::size_t Program::stack_depth() const noexcept {
    return data_->stack_depth;
}

detail::ProgramStateData::ProgramStateData(const Program& program)
    : clocks(program.data())
    , blend_weights(program.data().blend_weight_count)
    , delta_stack(program.data().stack_depth)
    , slot_stack(program.data().stack_depth) {
    params.reserve(program.data().params.size());
    for (const detail::ParamInfo& param : program.data().params) {
        params.push_back(param.initial);
    }
    pose_stack.reserve(program.data().stack_depth);
    for (std::size_t i = 0; i < program.data().stack_depth; ++i) {
        pose_stack.emplace_back(program.skeleton());
    }
}

ProgramState::ProgramState(const Program& program)
    : program_(&program)
    , data_(std::make_unique<detail::ProgramStateData>(program)) {}

ProgramState::ProgramState(const ProgramState& other)
    : program_(other.program_)
    , data_(std::make_unique<detail::ProgramStateData>(*other.data_)) {}

ProgramState& ProgramState::operator=(const ProgramState& other) {
    if (this != &other) {
        program_ = other.program_;
        data_ = std::make_unique<detail::ProgramStateData>(*other.data_);
    }
    return *this;
}

ProgramState::ProgramState(ProgramState&&) noexcept = default;
ProgramState& ProgramState::operator=(ProgramState&&) noexcept = default;
ProgramState::~ProgramState() = default;

float ProgramState::clip_time(std::size_t slot) const noexcept {
    return data_->clocks.time(slot);
}

float ProgramState::clip_advance(std::size_t slot) const noexcept {
    return data_->clocks.advance(slot);
}

void ProgramState::set_clip_time(std::size_t slot, float seconds) noexcept {
    data_->clocks.set_time(slot, seconds);
}

float ProgramState::cycle(std::size_t space) const noexcept {
    return data_->clocks.cycle(space);
}

void ProgramState::set_cycle(std::size_t space, float cycle) noexcept {
    data_->clocks.set_cycle(space, cycle);
}

void ProgramState::set(ParamId param, float value) noexcept {
    BYTEE_ANIM_ASSERT(param.index() < data_->params.size(), "parameter {} out of range [0, {})", param.index(),
                      data_->params.size());
    data_->params[param.index()] = value;
}

bool ProgramState::set(std::string_view name, float value) noexcept {
    const std::optional<ParamId> param = program_->find_param(name);
    if (!param) {
        return false;
    }
    data_->params[param->index()] = value;
    return true;
}

float ProgramState::get(ParamId param) const noexcept {
    BYTEE_ANIM_ASSERT(param.index() < data_->params.size(), "parameter {} out of range [0, {})", param.index(),
                      data_->params.size());
    return data_->params[param.index()];
}

void ProgramState::update(float seconds) noexcept {
    // Synced spaces advance at the rate their current weights give.
    for (const detail::BlendSpace& space : program_->data().blend_spaces) {
        if (space.sync) {
            detail::blend_space_weights(space, data_->params, space.weights_in(std::span{data_->blend_weights}));
        }
    }
    data_->clocks.update(seconds, data_->blend_weights);
}

void ProgramState::reset() noexcept {
    data_->clocks.reset();
    std::ranges::transform(program_->data().params, data_->params.begin(), &detail::ParamInfo::initial);
}

void ProgramState::blend_space_weights(std::size_t index, std::span<float> weights) const noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(index < program.blend_spaces.size(), "blend space {} out of range [0, {})", index,
                      program.blend_spaces.size());
    const detail::BlendSpace& space = program.blend_spaces[index];
    BYTEE_ANIM_ASSERT(weights.size() >= space.samples.size(), "{} weights for {} samples", weights.size(),
                      space.samples.size());
    detail::blend_space_weights(space, data_->params, weights);
}

void ProgramState::evaluate(Pose& pose) noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(pose.joint_count() == program.skeleton->joint_count(), "pose has {} joints, program {}",
                      pose.joint_count(), program.skeleton->joint_count());
    detail::PoseLane lane{program, data_->clocks.times()};
    [[maybe_unused]] const std::size_t results =
        detail::Interpreter{program, data_->params, data_->blend_weights, lane, std::span{data_->pose_stack}}.run();
    BYTEE_ANIM_ASSERT(results == 1, "program left {} poses on the stack", results);
    pose = data_->pose_stack[0]; // same sizes: copies without allocating
}

void ProgramState::clip_weights(std::span<float> weights) noexcept {
    const std::size_t count = program_->clip_count();
    BYTEE_ANIM_ASSERT(weights.size() >= count, "{} weights for {} clips", weights.size(), count);
    std::fill_n(weights.begin(), count, 0.0f);
    detail::SlotWeightLane lane{weights};
    detail::Interpreter{program_->data(), data_->params, data_->blend_weights, lane, std::span{data_->slot_stack}}
        .run();
}

JointDelta ProgramState::joint_delta(JointIndex joint) noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(joint < program.skeleton->joint_count(), "joint {} out of range [0, {})", joint,
                      program.skeleton->joint_count());
    detail::DeltaLane lane{program, joint, data_->clocks.times(), data_->clocks.advances()};
    const std::size_t results =
        detail::Interpreter{program, data_->params, data_->blend_weights, lane, std::span{data_->delta_stack}}.run();
    return results == 1 ? data_->delta_stack[0] : JointDelta{};
}

} // namespace bytee::anim
