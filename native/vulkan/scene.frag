#version 450
#extension GL_GOOGLE_include_directive : require
#include "frame.glsl"
layout(set=0, binding=1) uniform sampler2D shadowDepth;
layout(location=0) in vec2 uv;
layout(location=1) in vec4 baseColor;
layout(location=2) in vec3 normalEye;
layout(location=3) in vec3 positionEye;
layout(location=4) in vec3 shadowPosition;
layout(location=0) out vec4 outColor;

// Keep lighting, nine depth comparisons and filmic mapping aligned with scene_lighting.py.
void main() {
    if (draw.kind == SKY) {
        vec3 ray = normalize(positionEye);
        float elevation = max(0., ray.y);
        float daylight = smoothstep(-.12, .20, frame.sunWorld.y);
        vec3 sky = mix(vec3(.995, .998, 1.), vec3(.54, .83, .98), pow(elevation, 1.25));
        float sun = pow(max(0., dot(ray, frame.sunWorld.xyz)), 120.);
        sky = mix(sky, vec3(1., .96, .83), sun);
        outColor = vec4(mix(vec3(.02, .035, .07), sky, daylight), 1.);
        return;
    }
    vec4 base = baseColor * texture(albedo, uv);
#ifdef CUTOUT
    if (base.a <= draw.emissiveCutoff.a) discard;
#endif
    if (draw.kind == UNLIT || draw.kind == HUD) {
        outColor = base;
        return;
    }
    vec3 n = normalize(normalEye);
    float cosine = max(dot(n, frame.sunEye.xyz), 0.0);
    float visibility = 1.0;
    vec3 uvz = shadowPosition;
    if (frame.extents.z > 0.0 && all(greaterThan(uvz, vec3(0.0))) && all(lessThan(uvz, vec3(1.0)))) {
        float receiverDepth = uvz.z - (0.00035 + (1.0 - cosine) * 0.001);
        float lit = 0.0;
        for (int i = -1; i <= 1; ++i) {
            for (int j = -1; j <= 1; ++j) {
                float depth = texture(shadowDepth, uvz.xy + vec2(float(i), float(j)) * frame.extents.z).r;
                lit += step(receiverDepth, depth);
            }
        }
        visibility = lit / 9.0;
    }
    float ambientDay = mix(.014, 1.0, smoothstep(-.15, .22, frame.sunWorld.y));
    float directDay = smoothstep(-.02, .10, frame.sunWorld.y);
    vec3 light = vec3(2.7, 3.0, 3.5) * draw.response.x * ambientDay;
    light += vec3(36.0, 32.0, 27.0) * draw.response.y * cosine * visibility * directDay;
    vec3 halfDir = normalize(frame.sunEye.xyz - normalize(positionEye));
    float spec = directDay * cosine * visibility * draw.response.z * pow(max(0.0, dot(n, halfDir)), max(1.0, draw.response.w));
    vec3 linear = pow(base.rgb, vec3(2.2)) * light + spec * vec3(1.0, .94, .85) + draw.emissiveCutoff.rgb;
    // Filmic shoulder prevents bright materials clipping before the display transform.
    vec3 mapped = (linear * (2.51 * linear + .03)) / (linear * (2.43 * linear + .59) + .14);
    outColor = vec4(pow(clamp(mapped, 0.0, 1.0), vec3(1.0 / 2.2)), base.a);
}
