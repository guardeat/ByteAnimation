#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

// A large quad at y = 0 around the camera (two triangles from gl_VertexIndex), following it in whole cells so the
// checkerboard stays fixed in the world.
const vec2 k_corners[6] = vec2[](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));

layout(location = 0) out vec3 out_world_position;

void main() {
    const float cell = pc.camera_position.w;
    const vec2 center = floor(pc.camera_position.xz / cell) * cell;
    const vec2 xz = center + k_corners[gl_VertexIndex] * (400.0 * cell);
    out_world_position = vec3(xz.x, 0.0, xz.y);
    gl_Position = pc.view_projection * vec4(out_world_position, 1.0);
}
