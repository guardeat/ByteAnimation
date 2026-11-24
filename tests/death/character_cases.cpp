// Death test cases for goal sets and characters.

#include "cases.hpp"
#include "fixtures.hpp"

#include <bytee/anim/character.hpp>
#include <bytee/anim/goals.hpp>

namespace anim = bytee::anim;

namespace bytee::tests::death {

// Asking a goal set for the settings of another kind of goal than the one added.
void goal_of_another_kind() {
    const anim::Skeleton skeleton = chain_skeleton(3);
    anim::Goals goals{skeleton};
    const anim::GoalId reach = goals.add(*anim::two_bone_goal(skeleton, skeleton.name(2)));
    static_cast<void>(goals.look_at(reach));
}

// A layer id the character never handed out.
void layer_out_of_range() {
    const anim::Skeleton skeleton = chain_skeleton(1);
    anim::Character character{skeleton};
    character.set_layer_weight(anim::LayerId{2}, 0.5f);
}

} // namespace bytee::tests::death
