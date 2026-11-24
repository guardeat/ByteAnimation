#pragma once

// Death test cases: each one commits a programmer error that must abort with an assert report (tests/CMakeLists.txt
// lists every case with the report it expects). No includes on purpose: assert_failure.cpp includes nothing but
// config.hpp (it forces asserts on).

namespace bytee::tests::death {

// The assert macro itself (assert_failure.cpp).
void assert_failure();

// Poses, skeletons, clips, contacts and the inertializer (pose_cases.cpp).
void pose_size_mismatch();
void model_output_size_mismatch();
void blend_pose_size_mismatch();
void blend_mask_size_mismatch();
void add_pose_delta_size_mismatch();
void joint_out_of_range();
void subtree_end_out_of_range();
void clip_pose_mismatch();
void clip_joint_out_of_range();
void find_feet_other_skeleton();
void detect_contacts_other_skeleton();
void inertializer_pose_mismatch();
void inertializer_halflife_not_positive();

// Motion builders, programs and program states (motion_cases.cpp).
void motion_other_builder();
void additive_other_builder();
void blend_space_other_builder();
void blend_empty_motion();
void additive_empty_motion();
void program_clip_slot_out_of_range();
void program_param_name_out_of_range();
void param_of_other_program();
void clip_time_slot_out_of_range();
void evaluate_pose_mismatch();
void blend_space_out_of_range();
void blend_space_weights_too_few();
void clip_weights_too_few();

// Goal sets and characters (character_cases.cpp).
void goal_of_another_kind();
void layer_out_of_range();

} // namespace bytee::tests::death
