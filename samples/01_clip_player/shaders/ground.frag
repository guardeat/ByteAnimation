#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 in_world_position;
layout(location = 0) out vec4 out_color;

void main() {
    const vec2 cell = floor(in_world_position.xz / pc.camera_position.w);
    const float checker = mod(cell.x + cell.y, 2.0);
    const vec3 albedo = mix(vec3(0.42, 0.45, 0.40), vec3(0.52, 0.55, 0.50), checker);
    out_color = vec4(shade(albedo, vec3(0.0, 1.0, 0.0), in_world_position), 1.0);
}
