#version 450
#extension GL_GOOGLE_include_directive : require
#include "frame.glsl"

layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 texcoord;
layout(location=3) in vec4 color;
layout(location=0) out vec2 uv;
#ifndef SHADOW
layout(location=1) out vec4 baseColor;
layout(location=2) out vec3 normalEye;
layout(location=3) out vec3 positionEye;
layout(location=4) out vec3 shadowPosition;
#endif

struct Influence { vec4 joints; vec4 weights; };
layout(std430, set=0, binding=2) readonly buffer Weights { Influence influences[]; };
layout(std430, set=0, binding=3) readonly buffer Palette { vec4 rows[]; };

void main() {
    uv = texcoord;
    vec3 p = position, n = normal;
    if (draw.kind == SKIN) {
        Influence skin = influences[gl_VertexIndex];
        p = vec3(0.);
        n = vec3(0.);
        for (int i = 0; i < 4; ++i) {
            float w = skin.weights[i];
            if (w == 0.) continue;
            int offset = int(skin.joints[i]) * 6;
            for (int k = 0; k < 3; ++k) {
                p[k] += dot(vec4(position * w, w), rows[offset+k]);
                n[k] += dot(normal * w, rows[offset+3+k].xyz);
            }
        }
    }
#ifdef SHADOW
    // Sample coordinates and the shadow raster share the same positive Y axis.
    gl_Position = frame.light * (draw.transform * vec4(p, 1.));
#else
    baseColor = color * draw.tint;
    vec4 eye = draw.transform * vec4(p, 1.);
    if (draw.kind == HUD || draw.kind == SKY) {
        gl_Position = eye;
        positionEye = mat3(frame.worldFromEye) * vec3(eye.xy * frame.extents.xy, -1.);
        normalEye = shadowPosition = vec3(0.);
    } else {
        gl_Position = frame.projection * eye;
        positionEye = eye.xyz;
        normalEye = mat3(draw.transform) * n;
        shadowPosition = (frame.shadowFromEye * eye).xyz * .5 + .5;
    }
    gl_Position.y = -gl_Position.y;
#endif
    gl_Position.z = .5 * (gl_Position.z + gl_Position.w);
}
