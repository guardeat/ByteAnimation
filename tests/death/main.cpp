// Runs the death test case named by the first argument. A case that returns did not abort: exit code 1, which
// expect_abort.cmake reports as a failure.

#include "cases.hpp"

#include <array>
#include <cstdio>
#include <string_view>

namespace {

struct DeathCase {
    std::string_view name;
    void (*run)();
};

namespace death = bytee::tests::death;

constexpr std::array k_cases{
    DeathCase{"assert_failure", death::assert_failure},
    DeathCase{"pose_size_mismatch", death::pose_size_mismatch},
    DeathCase{"model_output_size_mismatch", death::model_output_size_mismatch},
    DeathCase{"blend_pose_size_mismatch", death::blend_pose_size_mismatch},
    DeathCase{"blend_mask_size_mismatch", death::blend_mask_size_mismatch},
    DeathCase{"add_pose_delta_size_mismatch", death::add_pose_delta_size_mismatch},
    DeathCase{"joint_out_of_range", death::joint_out_of_range},
    DeathCase{"subtree_end_out_of_range", death::subtree_end_out_of_range},
    DeathCase{"clip_pose_mismatch", death::clip_pose_mismatch},
    DeathCase{"clip_joint_out_of_range", death::clip_joint_out_of_range},
    DeathCase{"find_feet_other_skeleton", death::find_feet_other_skeleton},
    DeathCase{"detect_contacts_other_skeleton", death::detect_contacts_other_skeleton},
    DeathCase{"inertializer_pose_mismatch", death::inertializer_pose_mismatch},
    DeathCase{"inertializer_halflife_not_positive", death::inertializer_halflife_not_positive},
    DeathCase{"motion_other_builder", death::motion_other_builder},
    DeathCase{"additive_other_builder", death::additive_other_builder},
    DeathCase{"blend_space_other_builder", death::blend_space_other_builder},
    DeathCase{"blend_empty_motion", death::blend_empty_motion},
    DeathCase{"additive_empty_motion", death::additive_empty_motion},
    DeathCase{"program_clip_slot_out_of_range", death::program_clip_slot_out_of_range},
    DeathCase{"program_param_name_out_of_range", death::program_param_name_out_of_range},
    DeathCase{"param_of_other_program", death::param_of_other_program},
    DeathCase{"clip_time_slot_out_of_range", death::clip_time_slot_out_of_range},
    DeathCase{"evaluate_pose_mismatch", death::evaluate_pose_mismatch},
    DeathCase{"blend_space_out_of_range", death::blend_space_out_of_range},
    DeathCase{"blend_space_weights_too_few", death::blend_space_weights_too_few},
    DeathCase{"clip_weights_too_few", death::clip_weights_too_few},
    DeathCase{"goal_of_another_kind", death::goal_of_another_kind},
    DeathCase{"layer_out_of_range", death::layer_out_of_range},
};

} // namespace

int main(int argc, char** argv) {
    const std::string_view name = argc == 2 ? std::string_view{argv[1]} : std::string_view{};
    for (const DeathCase& death_case : k_cases) {
        if (death_case.name == name) {
            death_case.run();
            return 1;
        }
    }
    std::fprintf(stderr, "usage: bytee_anim_death_tests <case>; unknown case '%.*s'\n", static_cast<int>(name.size()),
                 name.data());
    return 2;
}
