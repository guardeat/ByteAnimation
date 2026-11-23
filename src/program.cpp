#include <bytee/anim/program.hpp>

#include <algorithm>
#include <array>
#include <cmath>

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
    , clip_advances_(program.clip_slots_.size())
    , delta_stack_(program.stack_depth_)
    , range_stack_(program.stack_depth_)
    , params_(program.param_defaults_)
    , weights_(program.blend_space_weight_count_)
    , sync_phases_(program.blend_spaces_.size()) {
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

float ProgramState::clip_advance(std::size_t slot) const noexcept {
    BYTEE_ANIM_ASSERT(slot < clip_advances_.size(), "clip slot {} out of range [0, {})", slot, clip_advances_.size());
    return clip_advances_[slot];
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
    const Program& program = *program_;
    for (std::size_t slot = 0; slot < clip_times_.size(); ++slot) {
        const detail::ClipSlot& clip = program.clip_slots_[slot];
        if (!clip.synced) {
            const float before = clip_times_[slot];
            clip_times_[slot] = clip.clip->wrap_time(before + seconds * clip.options.speed, clip.options.wrap);
            clip_advances_[slot] =
                clip.options.wrap == Wrap::Loop ? seconds * clip.options.speed : clip_times_[slot] - before;
        }
    }
    // Synced spaces: the cycle advances at the blend of the clips' rates (cycles per second). Clip i runs through its
    // k_i segments per cycle; at its current phase, one segment takes segment_duration seconds.
    for (std::size_t space = 0; space < program.blend_spaces_.size(); ++space) {
        const detail::BlendSpaceDesc& desc = program.blend_spaces_[space];
        if (!desc.sync) {
            continue;
        }
        const std::span<float> weights =
            std::span{weights_}.subspan(program.blend_space_offsets_[space], desc.positions.size());
        blend_space_weights(space, weights);
        float rate = 0.0f;
        for (std::size_t i = 0; i < desc.positions.size(); ++i) {
            const std::uint32_t slot = desc.sample_clip_slots[i];
            if (slot == 0xFFFFFFFFu || weights[i] <= 0.0f) {
                continue;
            }
            const detail::ClipSlot& clip = program.clip_slots_[slot];
            const auto segments = static_cast<float>(clip.clip->phase_segments());
            const float segment = clip.clip->segment_duration(sync_phases_[space] * segments);
            if (segment > 0.0f) {
                rate += weights[i] * clip.options.speed / (segment * segments);
            }
        }
        float cycle = std::fmod(sync_phases_[space] + rate * seconds, 1.0f);
        if (cycle < 0.0f) {
            cycle += 1.0f;
        }
        sync_phases_[space] = cycle < 1.0f ? cycle : 0.0f;
        std::array<float, k_max_blend_samples> before{};
        for (std::size_t i = 0; i < desc.positions.size(); ++i) {
            before[i] = desc.sample_clip_slots[i] != 0xFFFFFFFFu ? clip_times_[desc.sample_clip_slots[i]] : 0.0f;
        }
        apply_sync(space);
        // Advances: the time difference, unwrapped in the direction the cycle moved (less than one loop per update).
        for (std::size_t i = 0; i < desc.positions.size(); ++i) {
            const std::uint32_t slot = desc.sample_clip_slots[i];
            if (slot == 0xFFFFFFFFu) {
                continue;
            }
            const float duration = program.clip_slots_[slot].clip->duration();
            float advance = clip_times_[slot] - before[i];
            if (rate * seconds > 0.0f && advance < 0.0f) {
                advance += duration;
            } else if (rate * seconds < 0.0f && advance > 0.0f) {
                advance -= duration;
            }
            clip_advances_[slot] = advance;
        }
    }
}

float ProgramState::sync_phase(std::size_t space) const noexcept {
    BYTEE_ANIM_ASSERT(space < sync_phases_.size(), "blend space {} out of range [0, {})", space, sync_phases_.size());
    return sync_phases_[space];
}

void ProgramState::set_sync_phase(std::size_t space, float cycle) noexcept {
    BYTEE_ANIM_ASSERT(space < sync_phases_.size(), "blend space {} out of range [0, {})", space, sync_phases_.size());
    float wrapped = std::fmod(cycle, 1.0f);
    if (wrapped < 0.0f) {
        wrapped += 1.0f;
    }
    sync_phases_[space] = wrapped < 1.0f ? wrapped : 0.0f;
    apply_sync(space);
}

void ProgramState::apply_sync(std::size_t space) noexcept {
    const Program& program = *program_;
    const detail::BlendSpaceDesc& desc = program.blend_spaces_[space];
    if (!desc.sync) {
        return;
    }
    for (const std::uint32_t slot : desc.sample_clip_slots) {
        if (slot != 0xFFFFFFFFu) {
            const Clip& clip = *program.clip_slots_[slot].clip;
            clip_times_[slot] = clip.time_at_phase(sync_phases_[space] * static_cast<float>(clip.phase_segments()));
        }
    }
}

void ProgramState::reset() noexcept {
    for (std::size_t slot = 0; slot < clip_times_.size(); ++slot) {
        set_clip_time(slot, program_->clip_slots_[slot].options.start_time);
    }
    std::ranges::copy(program_->param_defaults_, params_.begin());
    std::ranges::fill(sync_phases_, 0.0f);
    std::ranges::fill(clip_advances_, 0.0f);
    for (std::size_t space = 0; space < sync_phases_.size(); ++space) {
        apply_sync(space);
    }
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

namespace bytee::anim {

namespace {

// `joint`'s delta over [time - advance, time] in `clip` (time already wrapped): looping clips add a full loop's
// movement per seam crossed.
JointDelta clip_delta(const Clip& clip, JointIndex joint, float time, float advance, Wrap wrap) noexcept {
    const auto at = [&](float t) { return clip.sample_joint(joint, t, Wrap::Clamp); };
    const auto delta = [](const math::Transform& from, const math::Transform& to) {
        return JointDelta{to.translation - from.translation, to.rotation * math::conjugate(from.rotation)};
    };
    const auto then = [](const JointDelta& first, const JointDelta& second) {
        return JointDelta{first.translation + second.translation, second.rotation * first.rotation};
    };
    const float duration = clip.duration();
    if (advance == 0.0f || duration <= 0.0f) {
        return {};
    }
    if (wrap == Wrap::Clamp) {
        return delta(at(std::clamp(time - advance, 0.0f, duration)), at(time));
    }
    const float start = time - advance; // unwrapped
    const float loops = std::floor(start / duration);
    const float start_in_clip = start - loops * duration;
    const auto crossings = static_cast<int>(advance > 0.0f ? -loops : loops);
    if (crossings == 0) {
        return delta(at(start_in_clip), at(time));
    }
    const math::Transform first = at(0.0f);
    const math::Transform last = at(duration);
    JointDelta total;
    if (advance > 0.0f) { // forward over the end: to the end, whole loops, then from the start
        total = delta(at(start_in_clip), last);
        for (int i = 1; i < crossings; ++i) {
            total = then(total, delta(first, last));
        }
        total = then(total, delta(first, at(time)));
    } else { // backward over the start
        total = delta(at(start_in_clip), first);
        for (int i = 1; i < crossings; ++i) {
            total = then(total, delta(last, first));
        }
        total = then(total, delta(last, at(time)));
    }
    return total;
}

} // namespace

void ProgramState::clip_weights(std::span<float> weights) noexcept {
    const Program& program = *program_;
    BYTEE_ANIM_ASSERT(weights.size() >= clip_times_.size(), "{} weights for {} clips", weights.size(),
                      clip_times_.size());
    std::fill(weights.begin(), weights.begin() + static_cast<std::ptrdiff_t>(clip_times_.size()), 0.0f);
    // Clip slots follow emission order, so every subtree covers a contiguous range of slots: the stack holds ranges.
    using Range = std::array<std::uint32_t, 2>; // [first, end)
    const std::span<Range> stack = range_stack_;
    const auto scale = [&](const Range& range, float factor) {
        for (std::uint32_t slot = range[0]; slot < range[1]; ++slot) {
            weights[slot] *= factor;
        }
    };
    std::size_t top = 0;
    std::uint32_t next_slot = 0;
    const std::span<const detail::Instruction> code = program.code_;
    for (std::size_t pc = 0; pc < code.size(); ++pc) {
        const detail::Instruction& instruction = code[pc];
        const float weight =
            math::saturate(instruction.weight_param == 0xFFFF ? instruction.weight : params_[instruction.weight_param]);
        switch (instruction.op) {
        case detail::OpCode::Rest: stack[top++] = {next_slot, next_slot}; break;
        case detail::OpCode::Clip:
            weights[instruction.slot] = 1.0f;
            stack[top++] = {instruction.slot, instruction.slot + 1};
            next_slot = instruction.slot + 1;
            break;
        case detail::OpCode::Blend: {
            const Range b = stack[--top];
            const Range a = stack[top - 1];
            if (instruction.mask == 0xFFFF) {
                scale(a, 1.0f - weight);
                scale(b, weight);
            } else {
                const std::vector<float>& mask = program.masks_[instruction.mask];
                scale(b, weight * *std::max_element(mask.begin(), mask.end()));
            }
            stack[top - 1] = {a[0], b[1]};
            break;
        }
        case detail::OpCode::Additive: {
            const Range reference = stack[--top];
            const Range layer = stack[--top];
            scale(reference, 0.0f);
            scale(layer, instruction.mask == 0xFFFF
                             ? weight
                             : weight * *std::max_element(program.masks_[instruction.mask].begin(),
                                                          program.masks_[instruction.mask].end()));
            stack[top - 1][1] = reference[1];
            break;
        }
        case detail::OpCode::BlendSpaceBegin: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            blend_space_weights(instruction.slot,
                                std::span{weights_}.subspan(program.blend_space_offsets_[instruction.slot], count));
            break;
        }
        case detail::OpCode::SkipIfZero:
            if (weights_[program.blend_space_offsets_[instruction.slot] + instruction.sample] <= 0.0f) {
                // The skipped code's clips keep weight 0; count them so later ranges stay right.
                std::uint32_t skipped = 0;
                for (std::size_t i = pc + 1; i < instruction.jump; ++i) {
                    skipped += code[i].op == detail::OpCode::Clip ? 1u : 0u;
                }
                stack[top++] = {next_slot, next_slot + skipped};
                next_slot += skipped;
                pc = instruction.jump - 1u;
            }
            break;
        case detail::OpCode::BlendSpace: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            const std::size_t base = top - count;
            for (std::size_t i = 0; i < count; ++i) {
                scale(stack[base + i], weights_[program.blend_space_offsets_[instruction.slot] + i]);
            }
            stack[base][1] = stack[top - 1][1];
            top = base + 1;
            break;
        }
        }
    }
}

JointDelta ProgramState::joint_delta(JointIndex joint) noexcept {
    const Program& program = *program_;
    BYTEE_ANIM_ASSERT(joint < program.skeleton_->joint_count(), "joint {} out of range [0, {})", joint,
                      program.skeleton_->joint_count());
    const auto weight_of = [&](const detail::Instruction& instruction) {
        const float weight =
            math::saturate(instruction.weight_param == 0xFFFF ? instruction.weight : params_[instruction.weight_param]);
        return instruction.mask == 0xFFFF ? weight : weight * program.masks_[instruction.mask][joint];
    };
    const auto lerp = [](const JointDelta& a, const JointDelta& b, float t) {
        return JointDelta{math::lerp(a.translation, b.translation, t), math::nlerp(a.rotation, b.rotation, t)};
    };
    std::size_t top = 0;
    const std::span<const detail::Instruction> code = program.code_;
    for (std::size_t pc = 0; pc < code.size(); ++pc) {
        const detail::Instruction& instruction = code[pc];
        switch (instruction.op) {
        case detail::OpCode::Rest: delta_stack_[top++] = {}; break;
        case detail::OpCode::Clip: {
            const detail::ClipSlot& clip = program.clip_slots_[instruction.slot];
            delta_stack_[top++] =
                clip_delta(*clip.clip, joint, clip_times_[instruction.slot], clip_advances_[instruction.slot],
                           clip.synced ? Wrap::Loop : clip.options.wrap);
            break;
        }
        case detail::OpCode::Blend:
            delta_stack_[top - 2] = lerp(delta_stack_[top - 2], delta_stack_[top - 1], weight_of(instruction));
            --top;
            break;
        case detail::OpCode::Additive: {
            const JointDelta& base = delta_stack_[top - 3];
            const JointDelta& layer = delta_stack_[top - 2];
            const JointDelta& reference = delta_stack_[top - 1];
            const float w = weight_of(instruction);
            delta_stack_[top - 3] = {
                base.translation + (layer.translation - reference.translation) * w,
                math::normalize(base.rotation *
                                math::nlerp(math::Quat{}, math::conjugate(reference.rotation) * layer.rotation, w))};
            top -= 2;
            break;
        }
        case detail::OpCode::BlendSpaceBegin: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            blend_space_weights(instruction.slot,
                                std::span{weights_}.subspan(program.blend_space_offsets_[instruction.slot], count));
            break;
        }
        case detail::OpCode::SkipIfZero:
            if (weights_[program.blend_space_offsets_[instruction.slot] + instruction.sample] <= 0.0f) {
                delta_stack_[top++] = {};
                pc = instruction.jump - 1u;
            }
            break;
        case detail::OpCode::BlendSpace: {
            const std::size_t count = program.blend_spaces_[instruction.slot].positions.size();
            const std::size_t base = top - count;
            JointDelta total;
            float accumulated = 0.0f;
            bool first = true;
            for (std::size_t i = 0; i < count; ++i) {
                const float weight = weights_[program.blend_space_offsets_[instruction.slot] + i];
                if (weight <= 0.0f) {
                    continue;
                }
                accumulated += weight;
                total = first ? delta_stack_[base + i] : lerp(total, delta_stack_[base + i], weight / accumulated);
                first = false;
            }
            delta_stack_[base] = total;
            top = base + 1;
            break;
        }
        }
    }
    return top == 1 ? delta_stack_[0] : JointDelta{};
}

} // namespace bytee::anim
