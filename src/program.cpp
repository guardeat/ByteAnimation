#include <bytee/anim/program.hpp>

#include <algorithm>

namespace bytee::anim {

std::optional<Param> Program::find_param(std::string_view name) const noexcept {
    const auto found = std::ranges::find(param_names_, name);
    if (found == param_names_.end()) {
        return std::nullopt;
    }
    return Param{static_cast<std::uint16_t>(found - param_names_.begin())};
}

ProgramState::ProgramState(const Program& program)
    : program_(&program)
    , clip_times_(program.clip_slots_.size())
    , params_(program.param_defaults_)
    , weights_(program.blend_space_weight_count_) {
    stack_.reserve(program.stack_depth_);
    for (std::size_t i = 0; i < program.stack_depth_; ++i) {
        stack_.emplace_back(*program.skeleton_);
    }
    reset();
}

void ProgramState::set(Param param, float value) noexcept {
    BYTEE_ANIM_ASSERT(param.index < params_.size(), "parameter {} out of range [0, {})", param.index, params_.size());
    params_[param.index] = value;
}

bool ProgramState::set(std::string_view name, float value) noexcept {
    const std::optional<Param> param = program_->find_param(name);
    if (!param) {
        return false;
    }
    params_[param->index] = value;
    return true;
}

float ProgramState::get(Param param) const noexcept {
    BYTEE_ANIM_ASSERT(param.index < params_.size(), "parameter {} out of range [0, {})", param.index, params_.size());
    return params_[param.index];
}

float ProgramState::clip_time(std::size_t slot) const noexcept {
    BYTEE_ANIM_ASSERT(slot < clip_times_.size(), "clip slot {} out of range [0, {})", slot, clip_times_.size());
    return clip_times_[slot];
}

void ProgramState::set_clip_time(std::size_t slot, float seconds) noexcept {
    BYTEE_ANIM_ASSERT(slot < clip_times_.size(), "clip slot {} out of range [0, {})", slot, clip_times_.size());
    const detail::ClipSlot& clip = program_->clip_slots_[slot];
    clip_times_[slot] = clip.clip->wrap_time(seconds, clip.options.wrap);
}

void ProgramState::update(float seconds) noexcept {
    for (std::size_t slot = 0; slot < clip_times_.size(); ++slot) {
        const detail::ClipSlot& clip = program_->clip_slots_[slot];
        clip_times_[slot] = clip.clip->wrap_time(clip_times_[slot] + seconds * clip.options.speed, clip.options.wrap);
    }
}

void ProgramState::reset() noexcept {
    for (std::size_t slot = 0; slot < clip_times_.size(); ++slot) {
        set_clip_time(slot, program_->clip_slots_[slot].options.start_time);
    }
    std::ranges::copy(program_->param_defaults_, params_.begin());
}

namespace {

// Gradient band interpolation (R. S. Johansen, "Automated Semi-Procedural Animation for Character Locomotion", 2009,
// cartesian variant): sample i's weight is min over j != i of saturate(1 - (p - p_i) . (p_j - p_i) / |p_j - p_i|^2),
// then normalized. A sample alone has weight 1; at p_i only sample i has weight; in 1D it is linear interpolation
// between neighbors, clamped at the ends.
void gradient_band_weights(std::span<const math::Vec2> positions, math::Vec2 point, std::span<float> weights) {
    const std::size_t count = positions.size();
    float total = 0.0f;
    for (std::size_t i = 0; i < count; ++i) {
        float weight = 1.0f;
        const math::Vec2 to_point = point - positions[i];
        for (std::size_t j = 0; j < count && weight > 0.0f; ++j) {
            if (j == i) {
                continue;
            }
            const math::Vec2 edge = positions[j] - positions[i];
            weight = std::min(weight, math::saturate(1.0f - math::dot(to_point, edge) / math::dot(edge, edge)));
        }
        weights[i] = weight;
        total += weight;
    }
    // Every point gets some weight (the sample nearest along each direction keeps 1 - something > 0), but guard
    // against rounding: fall back to the first sample.
    if (total <= 0.0f) {
        std::fill(weights.begin(), weights.begin() + static_cast<std::ptrdiff_t>(count), 0.0f);
        weights[0] = 1.0f;
        return;
    }
    for (std::size_t i = 0; i < count; ++i) {
        weights[i] /= total;
    }
}

} // namespace

void ProgramState::blend_space_weights(std::size_t index, std::span<float> weights) const noexcept {
    const Program& program = *program_;
    BYTEE_ANIM_ASSERT(index < program.blend_spaces_.size(), "blend space {} out of range [0, {})", index,
                      program.blend_spaces_.size());
    const detail::BlendSpaceDesc& space = program.blend_spaces_[index];
    BYTEE_ANIM_ASSERT(weights.size() >= space.positions.size(), "{} weights for {} samples", weights.size(),
                      space.positions.size());
    const math::Vec2 point{params_[space.param_x], space.param_y == 0xFFFF ? 0.0f : params_[space.param_y]};
    gradient_band_weights(space.positions, point, weights);
}

void ProgramState::evaluate(Pose& pose) noexcept {
    const Program& program = *program_;
    BYTEE_ANIM_ASSERT(pose.joint_count() == program.skeleton_->joint_count(), "pose has {} joints, program {}",
                      pose.joint_count(), program.skeleton_->joint_count());
    const auto weight_of = [&](const detail::Instruction& instruction) {
        const float weight =
            instruction.weight_param == 0xFFFF ? instruction.weight : params_[instruction.weight_param];
        return math::saturate(weight);
    };
    const auto mask_of = [&](const detail::Instruction& instruction) {
        return instruction.mask == 0xFFFF ? std::span<const float>{}
                                          : std::span<const float>{program.masks_[instruction.mask]};
    };

    std::size_t top = 0; // number of poses on the stack
    const std::span<const detail::Instruction> code = program.code_;
    for (std::size_t pc = 0; pc < code.size(); ++pc) {
        const detail::Instruction& instruction = code[pc];
        switch (instruction.op) {
        case detail::OpCode::Rest: stack_[top++].reset_to_rest(*program.skeleton_); break;
        case detail::OpCode::Clip: {
            const detail::ClipSlot& clip = program.clip_slots_[instruction.slot];
            clip.clip->sample(clip_times_[instruction.slot], stack_[top++], clip.options.wrap);
            break;
        }
        case detail::OpCode::Blend:
            blend_poses(stack_[top - 2], stack_[top - 1], weight_of(instruction), mask_of(instruction),
                        stack_[top - 2]);
            --top;
            break;
        case detail::OpCode::Additive:
            add_pose_delta(stack_[top - 3], stack_[top - 2], stack_[top - 1], weight_of(instruction),
                           mask_of(instruction), stack_[top - 3]);
            top -= 2;
            break;
        case detail::OpCode::BlendSpaceBegin: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            blend_space_weights(instruction.slot,
                                std::span{weights_}.subspan(program.blend_space_offsets_[instruction.slot], count));
            break;
        }
        case detail::OpCode::SkipIfZero:
            if (weights_[program.blend_space_offsets_[instruction.slot] + instruction.sample] <= 0.0f) {
                ++top;                      // the sample's stack entry stays unwritten; its weight is zero
                pc = instruction.jump - 1u; // the loop's ++pc lands on the jump target
            }
            break;
        case detail::OpCode::BlendSpace: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            const std::span<const float> weights =
                std::span{weights_}.subspan(program.blend_space_offsets_[instruction.slot], count);
            const std::size_t base = top - count;
            // Accumulate the weighted samples into the first entry: result = nlerp(result, sample, w / total so far).
            float accumulated = 0.0f;
            bool first = true;
            for (std::size_t i = 0; i < count; ++i) {
                const float weight = weights[i];
                if (weight <= 0.0f) {
                    continue;
                }
                accumulated += weight;
                if (first) {
                    first = false;
                    if (i != 0) {
                        stack_[base] = stack_[base + i];
                    }
                } else {
                    blend_poses(stack_[base], stack_[base + i], weight / accumulated, {}, stack_[base]);
                }
            }
            top = base + 1;
            break;
        }
        }
    }
    BYTEE_ANIM_ASSERT(top == 1, "program left {} poses on the stack", top);
    pose = stack_[0]; // same sizes: copies without allocating
}

} // namespace bytee::anim
