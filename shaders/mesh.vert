#version 460

layout(push_constant) uniform PushConstants {
    mat4 view_projection;
    mat4 model;
} pc;

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec3 in_color;

layout(location = 0) out vec3 out_normal;  // World space.
layout(location = 1) out vec3 out_color;
layout(location = 2) out float out_view_depth;  // Distance along the view direction.

void main() {
    gl_Position = pc.view_projection * pc.model * vec4(in_position, 1.0);
    // Model transforms may scale each axis differently, which the inverse transpose
    // keeps normals perpendicular through.
    out_normal = transpose(inverse(mat3(pc.model))) * in_normal;
    out_color = in_color;
    // For a perspective projection, clip-space w is the view-space depth.
    out_view_depth = gl_Position.w;
}
