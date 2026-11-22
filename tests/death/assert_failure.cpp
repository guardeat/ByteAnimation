// A failing BYTEE_ANIM_ASSERT reports the condition, a formatted message and the location, then aborts.

#include <bytee/anim/config.hpp>

int main() {
    const int joint = 7;
    const int count = 4;
    BYTEE_ANIM_ASSERT(joint < count, "joint {} out of range [0, {})", joint, count);
    return 0;
}
