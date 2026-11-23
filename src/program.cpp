#include "blend_space_weights.hpp"
#include "program_data.hpp"
#include "program_interpreter.hpp"
#include "program_lanes.hpp"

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

std::string_view Program::param_name(std::size_t index) const noexcept {
    BYTEE_ANIM_ASSERT(index < data_->params.size(), "parameter {} out of range [0, {})", index, data_->params.size());
    return data_->params[index].name;
}

std::optional<Param> Program::find_param(std::string_view name) const noexcept {
    const auto found = std::ranges::find(data_->params, name, &detail::ParamInfo::name);
    if (found == data_->params.end()) {
        return std::nullopt;
    }
    return Param{static_cast<std::uint32_t>(found - data_->params.begin())};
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

ProgramState::ProgramState(const Program& program)
    : program_(&program)
    , clocks_(program.data())
    , blend_weights_(program.data().blend_weight_count)
    , delta_stack_(program.data().stack_depth)
    , slot_stack_(program.data().stack_depth) {
    for (const detail::ParamInfo& param : program.data().params) {
        params_.push_back(param.initial);
    }
    pose_stack_.reserve(program.data().stack_depth);
    for (std::size_t i = 0; i < program.data().stack_depth; ++i) {
        pose_stack_.emplace_back(program.skeleton());
    }
}

void ProgramState::set(Param param, float value) noexcept {
    BYTEE_ANIM_ASSERT(param.index() < params_.size(), "parameter {} out of range [0, {})", param.index(),
                      params_.size());
    params_[param.index()] = value;
}

bool ProgramState::set(std::string_view name, float value) noexcept {
    const std::optional<Param> param = program_->find_param(name);
    if (!param) {
        return false;
    }
    params_[param->index()] = value;
    return true;
}

float ProgramState::get(Param param) const noexcept {
    BYTEE_ANIM_ASSERT(param.index() < params_.size(), "parameter {} out of range [0, {})", param.index(),
                      params_.size());
    return params_[param.index()];
}

void ProgramState::update(float seconds) noexcept {
    // Synced spaces advance at the rate their current weights give.
    for (const detail::BlendSpace& space : program_->data().blend_spaces) {
        if (space.sync) {
            detail::blend_space_weights(space, params_, space.weights_in(std::span{blend_weights_}));
        }
    }
    clocks_.update(seconds, blend_weights_);
}

void ProgramState::reset() noexcept {
    clocks_.reset();
    std::ranges::transform(program_->data().params, params_.begin(), &detail::ParamInfo::initial);
}

void ProgramState::blend_space_weights(std::size_t index, std::span<float> weights) const noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(index < program.blend_spaces.size(), "blend space {} out of range [0, {})", index,
                      program.blend_spaces.size());
    const detail::BlendSpace& space = program.blend_spaces[index];
    BYTEE_ANIM_ASSERT(weights.size() >= space.samples.size(), "{} weights for {} samples", weights.size(),
                      space.samples.size());
    detail::blend_space_weights(space, params_, weights);
}

void ProgramState::evaluate(Pose& pose) noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(pose.joint_count() == program.skeleton->joint_count(), "pose has {} joints, program {}",
                      pose.joint_count(), program.skeleton->joint_count());
    detail::PoseLane lane{program, clocks_.times()};
    [[maybe_unused]] const std::size_t results =
        detail::Interpreter{program, params_, blend_weights_, lane, std::span{pose_stack_}}.run();
    BYTEE_ANIM_ASSERT(results == 1, "program left {} poses on the stack", results);
    pose = pose_stack_[0]; // same sizes: copies without allocating
}

void ProgramState::clip_weights(std::span<float> weights) noexcept {
    const std::size_t count = program_->clip_count();
    BYTEE_ANIM_ASSERT(weights.size() >= count, "{} weights for {} clips", weights.size(), count);
    std::fill_n(weights.begin(), count, 0.0f);
    detail::SlotWeightLane lane{weights};
    detail::Interpreter{program_->data(), params_, blend_weights_, lane, std::span{slot_stack_}}.run();
}

JointDelta ProgramState::joint_delta(JointIndex joint) noexcept {
    const detail::ProgramData& program = program_->data();
    BYTEE_ANIM_ASSERT(joint < program.skeleton->joint_count(), "joint {} out of range [0, {})", joint,
                      program.skeleton->joint_count());
    detail::DeltaLane lane{program, joint, clocks_.times(), clocks_.advances()};
    const std::size_t results =
        detail::Interpreter{program, params_, blend_weights_, lane, std::span{delta_stack_}}.run();
    return results == 1 ? delta_stack_[0] : JointDelta{};
}

} // namespace bytee::anim
