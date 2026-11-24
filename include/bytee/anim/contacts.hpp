#pragma once

// Foot contacts and sync markers, found by analyzing a clip's motion (model space, +Y up).
//
//   anim::Result<anim::Clip> walk = anim::annotate_contacts(skeleton, imported_walk);   // feet, contacts, markers
//   walk->in_contact(left_foot, time);
//
// Thresholds are relative to each joint's own motion and to the character's size, so a fox in centimeters and a
// human in meters need no tuning.

#include <bytee/anim/clip.hpp>
#include <bytee/anim/error.hpp>
#include <bytee/anim/skeleton.hpp>

#include <span>
#include <vector>

namespace bytee::anim {

// How find_feet recognizes the joints that reach the ground.
struct FootOptions {
    float sample_rate = 30.0f;         // analysis samples per second
    float ground_tolerance = 0.15f;    // a foot's lowest point is within this fraction of the character's height of
                                       // the lowest point of all candidates
    float max_subtree_fraction = 0.1f; // joints carrying more of the skeleton than this (hips, root nodes) are not feet
};

struct ContactOptions {
    float sample_rate = 60.0f;      // analysis samples per second
    float height_tolerance = 0.25f; // in contact below min + tolerance * (the joint's vertical range over the clip)
    FootOptions feet;               // annotate_contacts: which joints are feet
};

// The joints that reach the ground in `clip`: their lowest point is within `ground_tolerance` (15%) of the character's
// height of the lowest point of all candidate joints (a fox's front legs end at the wrist, a little above the ground).
// Of a chain touching the ground (foot and toe), the joint highest up the chain is kept; roots and joints carrying
// more than `max_subtree_fraction` (a tenth) of the skeleton (hips, a root node at the origin) are never feet. In
// skeleton order. `clip` is for `skeleton` (Clip::is_for; asserted).
[[nodiscard]] std::vector<JointIndex> find_feet(const Skeleton& skeleton, const Clip& clip,
                                                const FootOptions& options = {});

// The contact intervals of `joints` in `clip`: near the joint's lowest height, debounced (single-sample gaps closed,
// single-sample contacts dropped). Height only: most game clips are animated in place, where a planted foot slides
// backwards at walking speed, so horizontal speed says nothing. An interval touching both ends of the clip becomes
// one wrapping contact (looping). A joint that keeps its height is in contact throughout. `clip` is for `skeleton`
// (asserted).
[[nodiscard]] std::vector<Contact> detect_contacts(const Skeleton& skeleton, const Clip& clip,
                                                   std::span<const JointIndex> joints,
                                                   const ContactOptions& options = {});

// The start times of `joint`'s contacts, sorted: one sync marker each time it lands.
[[nodiscard]] std::vector<float> sync_markers_from(std::span<const Contact> contacts, JointIndex joint);

// `clip` with the contacts of find_feet's joints and sync markers from the first foot that lands at all. A clip
// without feet (or of duration 0) comes back unchanged.
[[nodiscard]] Result<Clip> annotate_contacts(const Skeleton& skeleton, const Clip& clip,
                                             const ContactOptions& options = {});

} // namespace bytee::anim
