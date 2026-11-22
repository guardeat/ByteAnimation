#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

// Debug lines (the skeleton), already in world space.
layout(location = 0) out vec4 out_color;

void main() {
    const LineVertex vertex = LineVertices(pc.vertices).vertices[gl_VertexIndex];
    out_color = vertex.color;
    gl_Position = pc.view_projection * vec4(vertex.position, 1.0);
}
