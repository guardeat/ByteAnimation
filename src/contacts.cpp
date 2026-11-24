#include <bytee/anim/contacts.hpp>
#include <bytee/anim/pose.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace bytee::anim {

namespace {

// Model-space joint positions at `samples` evenly spaced times over the clip (both ends included), row-major:
// positions[sample * joint_count + joint].
struct Trajectories {
    std::size_t samples = 0;
    float step = 0.0f; // seconds between samples
    std::vector<math::Vec3> positions;
};

Trajectories trajectories(const Skeleton& skeleton, const Clip& clip, float sample_rate) {
    Trajectories result;
    const std::size_t count = skeleton.joint_count();
    const float duration = clip.duration();
    result.samples =
        duration > 0.0f ? std::max<std::size_t>(static_cast<std::size_t>(std::ceil(duration * sample_rate)) + 1, 3) : 1;
    result.step = result.samples > 1 ? duration / static_cast<float>(result.samples - 1) : 0.0f;
    result.positions.resize(result.samples * count);
    Pose pose{skeleton};
    std::vector<math::Transform> model(count);
    for (std::size_t s = 0; s < result.samples; ++s) {
        clip.sample(static_cast<float>(s) * result.step, pose, Wrap::Clamp);
        to_model(skeleton, pose, model);
        for (std::size_t j = 0; j < count; ++j) {
            result.positions[s * count + j] = model[j].translation;
        }
    }
    return result;
}

// Closes single-sample gaps, then drops single-sample contacts.
void debounce(std::vector<bool>& touching) {
    const std::size_t samples = touching.size();
    for (std::size_t s = 1; s + 1 < samples; ++s) {
        if (!touching[s] && touching[s - 1] && touching[s + 1]) {
            touching[s] = true;
        }
    }
    for (std::size_t s = 0; s < samples; ++s) {
        const bool before = s > 0 && touching[s - 1];
        const bool after = s + 1 < samples && touching[s + 1];
        if (touching[s] && !before && !after) {
            touching[s] = false;
        }
    }
}

// The runs of touching samples as contact intervals of `joint`; a run ending at the clip's end merges with one
// starting at 0 (a contact over the loop seam).
std::vector<Contact> contact_runs(JointIndex joint, const std::vector<bool>& touching, float step, float duration) {
    const std::size_t samples = touching.size();
    std::vector<Contact> runs;
    for (std::size_t s = 0; s < samples;) {
        if (!touching[s]) {
            ++s;
            continue;
        }
        const std::size_t first = s;
        while (s < samples && touching[s]) {
            ++s;
        }
        runs.push_back({joint, static_cast<float>(first) * step, std::min(static_cast<float>(s - 1) * step, duration)});
    }
    if (runs.size() >= 2 && runs.front().start == 0.0f && touching[samples - 1]) {
        runs.front().start = runs.back().start;
        runs.pop_back();
    }
    return runs;
}

} // namespace

std::vector<JointIndex> find_feet(const Skeleton& skeleton, const Clip& clip, const FootOptions& options) {
    BYTEE_ANIM_ASSERT(clip.is_for(skeleton), "clip '{}' was built for another skeleton", clip.name());
    const std::size_t count = skeleton.joint_count();
    if (count == 0) {
        return {};
    }
    const Trajectories paths = trajectories(skeleton, clip, std::max(options.sample_rate, 1.0f));

    std::vector<float> lowest(count, std::numeric_limits<float>::max());
    float top = std::numeric_limits<float>::lowest();
    for (std::size_t s = 0; s < paths.samples; ++s) {
        for (std::size_t j = 0; j < count; ++j) {
            const float height = paths.positions[s * count + j].y;
            lowest[j] = std::min(lowest[j], height);
            top = std::max(top, height);
        }
    }
    // Joints in each subtree (subtrees are contiguous ranges).
    const auto subtree_size = [&](std::size_t joint) {
        return skeleton.subtree_end(static_cast<JointIndex>(joint)) - joint;
    };
    // At least a foot and toe chain of three joints, even on tiny skeletons.
    const auto largest_foot =
        std::max<std::size_t>(3, static_cast<std::size_t>(options.max_subtree_fraction * static_cast<float>(count)));
    std::vector<bool> candidate(count, false);
    float ground = std::numeric_limits<float>::max();
    for (std::size_t j = 0; j < count; ++j) {
        if (!skeleton.is_root(static_cast<JointIndex>(j)) && subtree_size(j) <= largest_foot) {
            ground = std::min(ground, lowest[j]);
        }
    }
    const float height = std::max(top - ground, 1e-6f);
    std::vector<JointIndex> feet;
    for (std::size_t j = 0; j < count; ++j) {
        const auto joint = static_cast<JointIndex>(j);
        if (skeleton.is_root(joint) || subtree_size(j) > largest_foot ||
            lowest[j] - ground > options.ground_tolerance * height) {
            continue;
        }
        candidate[j] = true;
        // Keep the joint highest up the chain: skip it when an ancestor is already a foot.
        bool ancestor_is_foot = false;
        for (JointIndex up = skeleton.parent(joint); up != k_no_parent; up = skeleton.parent(up)) {
            if (candidate[up]) {
                ancestor_is_foot = true;
                break;
            }
        }
        if (!ancestor_is_foot) {
            feet.push_back(joint);
        }
    }
    return feet;
}

std::vector<Contact> detect_contacts(const Skeleton& skeleton, const Clip& clip, std::span<const JointIndex> joints,
                                     const ContactOptions& options) {
    BYTEE_ANIM_ASSERT(clip.is_for(skeleton), "clip '{}' was built for another skeleton", clip.name());
    std::vector<Contact> contacts;
    if (clip.duration() <= 0.0f || joints.empty()) {
        return contacts;
    }
    const std::size_t count = skeleton.joint_count();
    const Trajectories paths = trajectories(skeleton, clip, std::max(options.sample_rate, 1.0f));
    const std::size_t samples = paths.samples;
    std::vector<bool> touching(samples);

    for (const JointIndex joint : joints) {
        BYTEE_ANIM_ASSERT(joint < count, "joint {} out of range [0, {})", joint, count);
        float low = std::numeric_limits<float>::max();
        float high = std::numeric_limits<float>::lowest();
        for (std::size_t s = 0; s < samples; ++s) {
            low = std::min(low, paths.positions[s * count + joint].y);
            high = std::max(high, paths.positions[s * count + joint].y);
        }
        const float height_limit = low + options.height_tolerance * (high - low);
        for (std::size_t s = 0; s < samples; ++s) {
            touching[s] = paths.positions[s * count + joint].y <= height_limit;
        }
        debounce(touching);
        const std::vector<Contact> runs = contact_runs(joint, touching, paths.step, clip.duration());
        contacts.insert(contacts.end(), runs.begin(), runs.end());
    }
    return contacts;
}

std::vector<float> sync_markers_from(std::span<const Contact> contacts, JointIndex joint) {
    std::vector<float> markers;
    for (const Contact& contact : contacts) {
        if (contact.joint == joint) {
            markers.push_back(contact.start);
        }
    }
    std::ranges::sort(markers);
    markers.erase(std::unique(markers.begin(), markers.end()), markers.end());
    return markers;
}

Result<Clip> annotate_contacts(const Skeleton& skeleton, const Clip& clip, const ContactOptions& options) {
    if (!clip.is_for(skeleton)) {
        return make_error(ErrorCode::InvalidArgument, "clip '{}' was built for another skeleton", clip.name());
    }
    const std::vector<JointIndex> feet = find_feet(skeleton, clip, options.feet);
    std::vector<Contact> contacts = detect_contacts(skeleton, clip, feet, options);
    std::vector<float> markers;
    for (const JointIndex foot : feet) {
        markers = sync_markers_from(contacts, foot);
        if (!markers.empty()) {
            break;
        }
    }
    // Markers must lie in [0, duration): a contact starting exactly at the end is the next loop's start.
    std::erase_if(markers, [&](float marker) { return marker >= clip.duration(); });
    return clip.with_contacts(std::move(contacts), std::move(markers));
}

} // namespace bytee::anim
