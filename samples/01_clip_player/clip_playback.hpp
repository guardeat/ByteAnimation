#pragma once

// The clips a Player shows: an anim::Character plays a program built here from the chosen clip, optionally blended
// with a second one (a 1D blend space over the "blend" parameter). Each change builds a new program, and the
// character fades to it.

#include <bytee/anim/character.hpp>
#include <bytee/anim/clip.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/anim/skeleton.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <utility>

namespace bytee::samples {

class ClipPlayback {
public:
    // Read on every update; the UI edits them through Player::Controls.
    struct Settings {
        float blend_weight = 0.5f;
        float halflife = 1e-3f; // of the fades between programs
        float rate = 1.0f;      // 0: paused (no clip time passes, fades continue)
    };

private:
    std::span<const anim::Clip> clips_;
    const anim::Skeleton* skeleton_;
    anim::Character animator_;
    std::unique_ptr<anim::Program> program_; // rebuilt when the clips, the sync or the loop mode change
    std::size_t clip_ = 0;
    std::optional<std::size_t> blend_clip_;
    bool sync_ = true; // keep the blended clips in phase (feet land together)
    bool loop_ = true;
    float blend_weight_ = 0.5f; // the "blend" parameter's initial value in the next program

public:
    // Plays the first clip (if there are clips) from the start. The skeleton and the clips must outlive the playback.
    ClipPlayback(const anim::Skeleton& skeleton, std::span<const anim::Clip> clips);
    // The animator refers to the program.
    ClipPlayback(const ClipPlayback&) = delete;
    ClipPlayback& operator=(const ClipPlayback&) = delete;

    [[nodiscard]] std::size_t clip_count() const noexcept { return clips_.size(); }
    [[nodiscard]] const anim::Clip* current_clip() const noexcept;
    [[nodiscard]] std::size_t clip() const noexcept { return clip_; }
    [[nodiscard]] std::optional<std::size_t> blend_clip() const noexcept { return blend_clip_; }
    [[nodiscard]] bool sync() const noexcept { return sync_; }
    [[nodiscard]] bool loop() const noexcept { return loop_; }
    void play(std::size_t clip, std::optional<std::size_t> blend_clip);
    void set_sync(bool sync);
    void set_loop(bool loop);

    // The timeline (see Player). Setters do nothing before the first program plays (no clips).
    [[nodiscard]] bool is_playing() const noexcept { return animator_.state() != nullptr; }
    [[nodiscard]] float time() const noexcept;
    void set_time(float seconds) noexcept;
    [[nodiscard]] float cycle() const noexcept;
    void set_cycle(float cycle) noexcept;

    void update(float seconds, const Settings& settings);
    [[nodiscard]] const anim::Pose& pose() const noexcept { return animator_.pose(); }
    [[nodiscard]] std::span<const anim::CharacterEvent> events() const noexcept { return animator_.events(); }
    [[nodiscard]] anim::Goals& goals() noexcept { return animator_.goals(); }
    // The clip that dominates the pose, and its time (for showing contacts).
    [[nodiscard]] std::pair<const anim::Clip*, float> dominant_clip() const noexcept;

private:
    void rebuild();
};

} // namespace bytee::samples
