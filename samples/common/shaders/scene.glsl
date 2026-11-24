// Shared by the scene shaders (scene_pass.hpp): push constants, vertex layouts and lighting.
#extension GL_EXT_buffer_reference : require
#extension GL_EXT_scalar_block_layout : require

// Matches SkinnedVertex in character_model.hpp.
struct SkinnedVertex {
    vec3 position; // mesh space (bind pose)
    uvec4 joints;  // skin joint indices
    vec4 weights;  // sum to 1
};

// Matches LineVertex in scene_pass.hpp.
struct LineVertex {
    vec3 position; // world space
    vec4 color;    // linear RGB, alpha
};

layout(buffer_reference, scalar, buffer_reference_align = 4) readonly buffer SkinnedVertices {
    SkinnedVertex vertices[];
};

layout(buffer_reference, scalar, buffer_reference_align = 4) readonly buffer LineVertices {
    LineVertex vertices[];
};

layout(buffer_reference, scalar, buffer_reference_align = 4) readonly buffer JointMatrices {
    mat4 matrices[]; // model[joint] * inverse_bind[joint], per skin joint
};

// Matches PushConstants in scene_pass.cpp (112 bytes).
layout(push_constant) uniform PushConstants {
    mat4 view_projection;
    vec4 camera_position; // xyz; w: ground cell size
    vec4 albedo;          // linear RGB
    SkinnedVertices vertices; // or LineVertices (lines.vert casts it)
    JointMatrices joints;
} pc;

const vec3 k_sky = vec3(0.55, 0.72, 0.92);
const vec3 k_sun_direction = normalize(vec3(0.4, 1.0, 0.3));

// Sun (Lambert) plus sky ambient, faded into the sky with distance (relative to the ground cell size, so small and
// large models look alike).
vec3 shade(vec3 albedo, vec3 normal, vec3 world_position) {
    const float sun = max(dot(normal, k_sun_direction), 0.0);
    const float sky = 0.5 + 0.5 * normal.y;
    const vec3 lit = albedo * (sun * vec3(1.0, 0.95, 0.85) + sky * 0.35 * k_sky);
    const float distance_in_cells = length(world_position - pc.camera_position.xyz) / pc.camera_position.w;
    const float fog = 1.0 - exp(-distance_in_cells * 0.015);
    return mix(lit, k_sky, fog);
}
