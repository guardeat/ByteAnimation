#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

// Linear blend skinning: each vertex is moved by up to four joint matrices, weighted.
layout(location = 0) out vec3 out_world_position;

void main() {
    const SkinnedVertex vertex = pc.vertices.vertices[gl_VertexIndex];
    const mat4 skin = vertex.weights.x * pc.joints.matrices[vertex.joints.x] +
                      vertex.weights.y * pc.joints.matrices[vertex.joints.y] +
                      vertex.weights.z * pc.joints.matrices[vertex.joints.z] +
                      vertex.weights.w * pc.joints.matrices[vertex.joints.w];
    const vec4 world_position = skin * vec4(vertex.position, 1.0);
    out_world_position = world_position.xyz;
    gl_Position = pc.view_projection * world_position;
}
