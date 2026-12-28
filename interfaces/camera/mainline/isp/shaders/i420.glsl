// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

// Writes 8x2 pixels, i.e. whole words of every plane, as I420 (BT.601, video
// range): begin(), add() for each 2x2 of them, then store().
layout(std430, set = 1, binding = 0) writeonly buffer Out { uint words[]; };

uint top[2], bottom[2], chroma_u, chroma_v;

// The tone curve is a rational function of the square root of linear light.
mediump vec3 curve(mediump vec3 v) {
    const mediump vec4 over = p.tone[0], under = p.tone[1];
    return clamp(v * (over.x + v * (over.y + v * (over.z + v * over.w))) /
                         (1.0 + v * (under.x + v * (under.y + v * under.z))),
                 0.0, 1.0);
}

void begin() {
    top = uint[2](0u, 0u);
    bottom = uint[2](0u, 0u);
    chroma_u = 0u;
    chroma_v = 0u;
}

// `pair` from the left; a and b above c and d, all square roots of linear light.
void add(int pair, mediump vec3 a, mediump vec3 b, mediump vec3 c, mediump vec3 d) {
    a = curve(a);
    b = curve(b);
    c = curve(c);
    d = curve(d);
    const mediump vec3 weights = vec3(65.481, 128.553, 24.966);
    const uvec4 luma = uvec4(
            vec4(dot(a, weights), dot(b, weights), dot(c, weights), dot(d, weights)) + 16.5);
    top[pair >> 1] |= (luma.x | luma.y << 8) << (16 * (pair & 1));
    bottom[pair >> 1] |= (luma.z | luma.w << 8) << (16 * (pair & 1));
    const mediump vec3 mean = (a + b + c + d) * 0.25;
    const mediump vec2 chroma = vec2(dot(mean, vec3(-37.797, -74.203, 112.0)),
                                     dot(mean, vec3(112.0, -93.786, -18.214)));
    const uvec2 value = uvec2(clamp(128.0 + p.saturation * chroma, 16.0, 240.0) + 0.5);
    chroma_u |= value.x << (8 * pair);
    chroma_v |= value.y << (8 * pair);
}

// `group` in units of 8x2 pixels.
void store(ivec2 group) {
    const int row = (group.y * 2 * p.y_stride + group.x * 8) / 4;
    words[row] = top[0];
    words[row + 1] = top[1];
    words[row + p.y_stride / 4] = bottom[0];
    words[row + p.y_stride / 4 + 1] = bottom[1];
    words[(p.u_offset + group.y * p.uv_stride) / 4 + group.x] = chroma_u;
    words[(p.v_offset + group.y * p.uv_stride) / 4 + group.x] = chroma_v;
}
