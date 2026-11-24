#pragma once

// Motions: code-first descriptions of how poses combine, compiled into a shared Program.
//
//   anim::MotionBuilder m{skeleton};
//   const anim::ParamId speed = m.param("speed");
//   const anim::Motion move = blend(m.clip(walk), m.clip(run), speed);       // 0: walk, 1: run
//   const anim::Motion body = blend(move, m.clip(wave), 1.0f, m.subtree_mask("spine"));   // wave on the upper body
//   const anim::Motion leaned = additive(body, m.clip(lean));                // lean delta relative to the rest pose
//   anim::Result<anim::Program> program = m.compile(leaned);
//
//   const anim::Motion locomotion = m.blend_space(speed, {{0.0f, idle}, {1.5f, walk}, {4.0f, run}});   // m/s
//
// A Motion is a small handle into its builder; combining motions records nodes, nothing is evaluated. The builder
// remembers the first mistake (unknown mask joint, clip of another skeleton, ...) and compile() reports it. The
// skeleton and every clip must outlive the builder and the compiled program.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/ids.hpp>
#include <bytee/anim/program.hpp>
#include <bytee/anim/skeleton.hpp>
#include <bytee/math/vec.hpp>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>

namespace bytee::anim {

namespace detail {
struct MotionGraph;
} // namespace detail

class MotionBuilder;

// Samples per blend space (weights are computed in a fixed-size scratch buffer of the program state).
inline constexpr std::size_t k_max_blend_samples = 64;

// A blend or layer weight: a constant in [0, 1], or a parameter (clamped to [0, 1] when evaluated). It converts
// implicitly from both on purpose: `blend(a, b, 0.5f)` and `blend(a, b, speed)` read like the math they describe.
class Weight {
private:
    std::variant<float, ParamId> value_;

public:
    constexpr Weight(float constant) noexcept
        : value_(constant) {}
    constexpr Weight(ParamId param) noexcept
        : value_(param) {}

    // The constant, for a constant weight.
    [[nodiscard]] constexpr std::optional<float> constant() const noexcept {
        const float* constant = std::get_if<float>(&value_);
        return constant != nullptr ? std::optional<float>{*constant} : std::nullopt;
    }
    // The parameter, for a parameter weight.
    [[nodiscard]] constexpr std::optional<ParamId> param() const noexcept {
        const ParamId* param = std::get_if<ParamId>(&value_);
        return param != nullptr ? std::optional<ParamId>{*param} : std::nullopt;
    }
};

struct ClipOptions {
    float speed = 1.0f; // playback rate; negative plays backwards
    Wrap wrap = Wrap::Loop;
    float start_time = 0.0f; // seconds, where the clip starts (and restarts on ProgramState::reset)
};

struct BlendSpaceOptions {
    // Keep the clips playing directly as samples in step: they share one cycle position that advances at the
    // weight-blended rate of the clips, and each clip plays at the time of that position (phase from its sync
    // markers, see Clip::phase_at). Synced clips loop; their own start time and wrap options are ignored.
    bool sync = false;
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

// A motion placed at a parameter value in a 1D blend space.
struct BlendSample {
    float position = 0.0f;
    Motion motion;
};

// A motion placed at a point in a 2D blend space.
struct BlendSample2D {
    math::Vec2 position;
    Motion motion;
};

class MotionBuilder {
private:
    const Skeleton* skeleton_;
    std::unique_ptr<detail::MotionGraph> graph_;
    std::optional<Error> error_; // the first mistake, reported by compile()

public:
    explicit MotionBuilder(const Skeleton& skeleton);
    ~MotionBuilder();

    // Motions point into the builder: it can be neither copied nor moved.
    MotionBuilder(const MotionBuilder&) = delete;
    MotionBuilder& operator=(const MotionBuilder&) = delete;

    [[nodiscard]] const Skeleton& skeleton() const noexcept { return *skeleton_; }

    // A parameter with a unique name and its initial value.
    [[nodiscard]] ParamId param(std::string name, float initial = 0.0f);

    // `weight` for `joint` and everything below it, 0 elsewhere.
    [[nodiscard]] MaskId subtree_mask(std::string_view joint, float weight = 1.0f);
    // One weight in [0, 1] per joint, in skeleton order.
    [[nodiscard]] MaskId mask(std::span<const float> weights);

    // The skeleton's rest pose (stiffness k_default_stiffness).
    [[nodiscard]] Motion rest();
    // Plays `clip` (built for this skeleton); its time advances with ProgramState::update.
    [[nodiscard]] Motion clip(const Clip& clip, ClipOptions options = {});
    // `a` blended toward `b` by `weight` (0: a, 1: b), limited by `mask` if given.
    [[nodiscard]] Motion blend(Motion a, Motion b, Weight weight, std::optional<MaskId> mask = std::nullopt);
    // `base` plus the difference between `layer` and the rest pose, scaled by `weight`, limited by `mask`.
    [[nodiscard]] Motion additive(Motion base, Motion layer, Weight weight = 1.0f,
                                  std::optional<MaskId> mask = std::nullopt);
    // `base` plus the difference between `layer` and `reference`.
    [[nodiscard]] Motion additive(Motion base, Motion layer, Motion reference, Weight weight = 1.0f,
                                  std::optional<MaskId> mask = std::nullopt);

    // Blends the samples by the parameter's value (any range, e.g. m/s): linear between neighboring positions,
    // the nearest end outside them. Positions are distinct and finite; at most k_max_blend_samples samples.
    [[nodiscard]] Motion blend_space(ParamId param, std::span<const BlendSample> samples,
                                     BlendSpaceOptions options = {});
    [[nodiscard]] Motion blend_space(ParamId param, std::initializer_list<BlendSample> samples,
                                     BlendSpaceOptions options = {}) {
        return blend_space(param, std::span{samples.begin(), samples.size()}, options);
    }
    // Blends the samples by the point (x, y) with gradient band interpolation (freeform, no triangulation): any
    // layout works, the weights are smooth, a sample's motion plays alone at its position, and points outside the
    // samples blend the nearest ones.
    [[nodiscard]] Motion blend_space(ParamId x, ParamId y, std::span<const BlendSample2D> samples,
                                     BlendSpaceOptions options = {});
    [[nodiscard]] Motion blend_space(ParamId x, ParamId y, std::initializer_list<BlendSample2D> samples,
                                     BlendSpaceOptions options = {}) {
        return blend_space(x, y, std::span{samples.begin(), samples.size()}, options);
    }

    // Compiles the motion into a program for this builder's skeleton. Reports the first recorded mistake as an
    // error (ErrorCode::InvalidArgument), or ErrorCode::InvalidArgument for motions of another builder.
    [[nodiscard]] Result<Program> compile(Motion output) const;

private:
    [[nodiscard]] bool owns(Motion motion) const noexcept { return motion.builder_ == this; }
    // The node just recorded, as a motion.
    [[nodiscard]] Motion added();
    [[nodiscard]] Motion add_blend_space(ParamId x, std::optional<ParamId> y, std::span<const BlendSample2D> samples,
                                         BlendSpaceOptions options);
    void fail(Error error);
    void check_param(ParamId param, std::string_view where);
    void check_weight(const Weight& weight, std::string_view where);
    void check_mask(std::optional<MaskId> mask, std::string_view where);
};

// Free-function forms: `blend(walk, run, speed)` reads like the math it describes.
[[nodiscard]] Motion blend(Motion a, Motion b, Weight weight, std::optional<MaskId> mask = std::nullopt);
[[nodiscard]] Motion additive(Motion base, Motion layer, Weight weight = 1.0f,
                              std::optional<MaskId> mask = std::nullopt);

} // namespace bytee::anim
