layout(set = 0, binding = 0) uniform Frame {
    mat4 projection;
    mat4 light;
    mat4 shadowFromEye;
    mat4 worldFromEye;
    vec4 sunEye;
    vec4 sunWorld;
    vec4 extents; // half frustum, inverse shadow resolution, unused
} frame;

layout(push_constant) uniform Draw {
    mat4 transform;
    vec4 response;
    vec4 emissiveCutoff;
    vec4 tint;
    int kind;
} draw;

const int SKIN = 1;
const int UNLIT = 2;
const int HUD = 3;
const int SKY = 4;
layout(set = 1, binding = 0) uniform sampler2D albedo;
