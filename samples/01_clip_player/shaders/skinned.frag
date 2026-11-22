#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 in_world_position;
layout(location = 0) out vec4 out_color;

void main() {
    // Faceted normals from screen-space derivatives: works for meshes with and without normals (the Fox has none).
    // dFdy follows framebuffer rows (downward), hence dFdy x dFdx for an outward normal.
    const vec3 normal = normalize(cross(dFdy(in_world_position), dFdx(in_world_position)));
    out_color = vec4(shade(pc.albedo.rgb, normal, in_world_position), 1.0);
}
