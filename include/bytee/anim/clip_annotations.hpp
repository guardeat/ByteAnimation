#pragma once

// Annotations: what a clip says about its motion besides keys: foot contacts, sync markers and named events.
//
//   anim::Result<anim::Clip> marked = clip.with_annotations({.contacts = contacts, .sync_markers = {0.25f}});
//
// Contacts and sync markers usually come from annotate_contacts (contacts.hpp), events from ClipBuilder::event.

#include <bytee/anim/skeleton.hpp>

#include <string>
#include <vector>

namespace bytee::anim {

// A joint touching the ground (or anything solid) from `start` to `end` seconds. In looping clips a contact may wrap
// around the end: `start > end` means [start, duration) and [0, end].
struct Contact {
    JointIndex joint = 0;
    float start = 0.0f;
    float end = 0.0f;

    friend bool operator==(const Contact&, const Contact&) = default;
};

// A named moment in a clip (a footstep sound, a hit frame, ...); reported by Character when playback crosses it.
struct ClipEvent {
    std::string name;
    float time = 0.0f;

    friend bool operator==(const ClipEvent&, const ClipEvent&) = default;
};

// A clip's annotations. Clip::with_annotations validates them; a clip keeps them sorted as noted.
struct ClipAnnotations {
    std::vector<Contact> contacts;   // sorted by joint, then start; times in [0, duration]
    std::vector<float> sync_markers; // where each cycle segment begins: sorted, distinct, in [0, duration)
    std::vector<ClipEvent> events;   // sorted by time (stable); named, times in [0, duration]
};

} // namespace bytee::anim
