#include "clip_playback.hpp"

#include <bytee/anim/motion.hpp>

namespace bytee::samples {

ClipPlayback::ClipPlayback(const anim::Skeleton& skeleton, std::span<const anim::Clip> clips)
    : clips_(clips)
    , skeleton_(&skeleton)
    , animator_(skeleton) {
    rebuild();
}

const anim::Clip* ClipPlayback::current_clip() const noexcept {
    return clips_.empty() ? nullptr : &clips_[clip_];
}

void ClipPlayback::play(std::size_t clip, std::optional<std::size_t> blend_clip) {
    clip_ = clip;
    blend_clip_ = blend_clip;
    rebuild();
}

void ClipPlayback::set_sync(bool sync) {
    sync_ = sync;
    rebuild();
}

void ClipPlayback::set_loop(bool loop) {
    loop_ = loop;
    rebuild();
}

float ClipPlayback::time() const noexcept {
    return is_playing() ? animator_.state()->clip_time(0) : 0.0f;
}

void ClipPlayback::set_time(float seconds) noexcept {
    if (anim::ProgramState* state = animator_.state()) {
        state->set_clip_time(0, seconds);
    }
}

float ClipPlayback::cycle() const noexcept {
    return is_playing() ? animator_.state()->cycle(0) : 0.0f;
}

void ClipPlayback::set_cycle(float cycle) noexcept {
    if (anim::ProgramState* state = animator_.state()) {
        state->set_cycle(0, cycle);
    }
}

void ClipPlayback::update(float seconds, const Settings& settings) {
    blend_weight_ = settings.blend_weight;
    animator_.set_halflife(settings.halflife);
    animator_.set_playback_rate(settings.rate);
    animator_.set("blend", settings.blend_weight); // no such parameter without a blended clip
    animator_.update(seconds);
}

std::pair<const anim::Clip*, float> ClipPlayback::dominant_clip() const noexcept {
    if (blend_clip_ && is_playing() && blend_weight_ > 0.5f) {
        return {&clips_[*blend_clip_], animator_.state()->clip_time(1)};
    }
    return {current_clip(), time()};
}

// The motion: the current clip, optionally blended with a second one by the "blend" parameter; played by the
// animator, which fades from the previous motion.
void ClipPlayback::rebuild() {
    if (clips_.empty()) {
        return;
    }
    anim::MotionBuilder m{*skeleton_};
    const anim::ClipOptions options{.wrap = loop_ ? anim::Wrap::Loop : anim::Wrap::Clamp};
    anim::Motion motion = m.clip(clips_[clip_], options);
    if (blend_clip_) { // a 1D blend space over the "blend" parameter: the clip at 0, the other clip at 1
        const anim::ParamId weight = m.param("blend", blend_weight_);
        motion =
            m.blend_space(weight, {{0.0f, motion}, {1.0f, m.clip(clips_[*blend_clip_], options)}}, {.sync = sync_});
    }
    anim::Result<anim::Program> compiled = m.compile(motion);
    if (!compiled) {
        return; // cannot happen with clips imported for this skeleton; the previous motion keeps playing
    }
    auto next = std::make_unique<anim::Program>(*std::move(compiled));
    static_cast<void>(animator_.play(*next)); // same skeleton: cannot fail
    program_ = std::move(next);               // the previous program is no longer referenced
}

} // namespace bytee::samples
