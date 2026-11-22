#pragma once

// Motions: code-first descriptions of how poses combine, compiled into a shared Program.
//
//   anim::MotionBuilder m{skeleton};
//   const anim::Param speed = m.param("speed");
//   const anim::Motion move = blend(m.clip(walk), m.clip(run), speed);       // 0: walk, 1: run
//   const anim::Motion body = blend(move, m.clip(wave), 1.0f, m.subtree_mask("spine"));   // wave on the upper body
//   const anim::Motion leaned = additive(body, m.clip(lean));                // lean delta relative to the rest pose
//   anim::Result<anim::Program> program = m.compile(leaned);
//
// A Motion is a small handle into its builder; combining motions records nodes, nothing is evaluated. The builder
// remembers the first mistake (unknown mask joint, clip of another skeleton, ...) and compile() reports it. The
// skeleton and every clip must outlive the builder and the compiled program.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/skeleton.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::anim {

class MotionBuilder;
class Program;

// A named float parameter of the program (blend weights read it, clamped to [0, 1]).
struct Param {
    std::uint16_t index = 0;
};

// Per-joint weights in [0, 1] limiting a blend or additive layer to part of the skeleton.
struct Mask {
    std::uint16_t index = 0;
};

// A blend or layer weight: a constant in [0, 1], or a parameter (clamped to [0, 1] when evaluated).
struct Weight {
    float constant = 1.0f;
    std::optional<Param> param;

    Weight(float value) noexcept // NOLINT: implicit on purpose (`blend(a, b, 0.5f)`)
        : constant(value) {}
    Weight(Param parameter) noexcept // NOLINT: implicit on purpose (`blend(a, b, speed)`)
        : param(parameter) {}
};

struct ClipOptions {
    float speed = 1.0f; // playback rate; negative plays backwards
    Wrap wrap = Wrap::Loop;
    float start_time = 0.0f; // seconds, where the clip starts (and restarts on ProgramState::reset)
};

// A node of a MotionBuilder: combine with the builder's functions or the free functions below.
class Motion {
private:
    MotionBuilder* builder_ = nullptr;
    std::uint32_t node_ = 0;

public:
    // An empty motion (belongs to no builder).
    Motion() noexcept = default;

    [[nodiscard]] bool is_valid() const noexcept { return builder_ != nullptr; }
    [[nodiscard]] MotionBuilder* builder() const noexcept { return builder_; }

private:
    friend class MotionBuilder;
    Motion(MotionBuilder* builder, std::uint32_t node) noexcept
        : builder_(builder)
        , node_(node) {}
};

namespace detail {

enum class MotionKind : std::uint8_t { Rest, Clip, Blend, Additive };

struct MotionNode {
    MotionKind kind = MotionKind::Rest;
    std::array<std::uint32_t, 3> inputs{}; // blend: a, b; additive: base, layer, reference
    std::uint32_t clip = 0;                // index into the builder's clips
    ClipOptions clip_options;
    float weight = 1.0f;
    std::uint16_t weight_param = 0xFFFF; // 0xFFFF: constant weight
    std::uint16_t mask = 0xFFFF;         // 0xFFFF: no mask
};

} // namespace detail

class MotionBuilder {
private:
    const Skeleton* skeleton_;
    std::vector<detail::MotionNode> nodes_;
    std::vector<const Clip*> clips_;
    std::vector<std::string> param_names_;
    std::vector<float> param_defaults_;
    std::vector<std::vector<float>> masks_;
    std::optional<Error> error_; // the first mistake, reported by compile()

public:
    explicit MotionBuilder(const Skeleton& skeleton);

    // Motions point into the builder: it can be neither copied nor moved.
    MotionBuilder(const MotionBuilder&) = delete;
    MotionBuilder& operator=(const MotionBuilder&) = delete;

    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    // A parameter with a unique name and its initial value.
    [[nodiscard]] Param param(std::string name, float initial = 0.0f);

    // `weight` for `joint` and everything below it, 0 elsewhere.
    [[nodiscard]] Mask subtree_mask(std::string_view joint, float weight = 1.0f);
    // One weight in [0, 1] per joint, in skeleton order.
    [[nodiscard]] Mask mask(std::span<const float> weights);

    // The skeleton's rest pose (stiffness k_default_stiffness).
    [[nodiscard]] Motion rest();
    // Plays `clip` (built for this skeleton); its time advances with ProgramState::update.
    [[nodiscard]] Motion clip(const Clip& clip, ClipOptions options = {});
    // `a` blended toward `b` by `weight` (0: a, 1: b), limited by `mask` if given.
    [[nodiscard]] Motion blend(Motion a, Motion b, Weight weight, std::optional<Mask> mask = std::nullopt);
    // `base` plus the difference between `layer` and the rest pose, scaled by `weight`, limited by `mask`.
    [[nodiscard]] Motion additive(Motion base, Motion layer, Weight weight = 1.0f,
                                  std::optional<Mask> mask = std::nullopt);
    // `base` plus the difference between `layer` and `reference`.
    [[nodiscard]] Motion additive(Motion base, Motion layer, Motion reference, Weight weight = 1.0f,
                                  std::optional<Mask> mask = std::nullopt);

    // Compiles the motion into a program for this builder's skeleton. Reports the first recorded mistake as an
    // error (ErrorCode::InvalidArgument), or ErrorCode::InvalidArgument for motions of another builder.
    [[nodiscard]] Result<Program> compile(Motion output) const;

private:
    [[nodiscard]] Motion add(const detail::MotionNode& node);
    [[nodiscard]] bool owns(Motion motion) const noexcept { return motion.builder_ == this; }
    [[nodiscard]] std::uint32_t node_of(Motion motion) const noexcept { return motion.node_; }
    void fail(Error error);
    [[nodiscard]] bool check_weight(const Weight& weight, std::string_view where);
    [[nodiscard]] bool check_mask(std::optional<Mask> mask, std::string_view where);
};

// Free-function forms: `blend(walk, run, speed)` reads like the math it describes.
[[nodiscard]] Motion blend(Motion a, Motion b, Weight weight, std::optional<Mask> mask = std::nullopt);
[[nodiscard]] Motion additive(Motion base, Motion layer, Weight weight = 1.0f, std::optional<Mask> mask = std::nullopt);

} // namespace bytee::anim

// compile() returns a Program: including motion.hpp is enough to use it.
#include <bytee/anim/program.hpp>
