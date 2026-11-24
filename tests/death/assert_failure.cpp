// A failing BYTEE_ANIM_ASSERT reports the condition, a formatted message and the location, then aborts.
//
// Asserts are forced on in this file whatever the build uses, so the macro is tested in every preset. Safe because the
// file includes nothing but config.hpp, whose only function is the same either way. The expected report
// (tests/CMakeLists.txt) names the assert's line: keep it on line 18.
#undef BYTEE_ANIM_DISABLE_ASSERTS
#ifndef BYTEE_ANIM_ENABLE_ASSERTS
    #define BYTEE_ANIM_ENABLE_ASSERTS
#endif

#include "cases.hpp"

#include <bytee/anim/config.hpp>

void bytee::tests::death::assert_failure() {
    const int joint = 7;
    const int count = 4;
    BYTEE_ANIM_ASSERT(joint < count, "joint {} out of range [0, {})", joint, count);
}
