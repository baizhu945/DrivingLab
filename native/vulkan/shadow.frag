#version 450
#extension GL_GOOGLE_include_directive : require
#include "frame.glsl"
layout(location=0) in vec2 uv;

void main() {
    if (draw.emissiveCutoff.a >= 0. && texture(albedo, uv).a <= draw.emissiveCutoff.a)
        discard;
}
