// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

// Bayer mosaic to RGB (Malvar-He-Cutler), and the colour correction matrix.

// Whether the pass after the temporal one was left out.
layout(constant_id = 0) const int kFromTemporal = 0;
layout(set = 2, binding = 2) uniform mediump sampler2D mosaic;
layout(set = 2, binding = 4) uniform mediump sampler2D denoised;

mediump vec4 block_at(ivec2 block) {
    return kFromTemporal != 0 ? texelFetch(denoised, block, 0) : texelFetch(mosaic, block, 0);
}

// The square root of the final linear light. Noise goes below 0 as well: cutting
// it off any earlier would make red and blue, which have the most, brighter.
// `around` is the brightness of the surroundings: that of the pixel itself would
// keep the colour of what the noise makes brighter, and be a tint, too.
mediump vec3 finish(mediump vec3 c, mediump float around) {
    c = c * p.veil.w - p.veil.rgb;
    const mediump vec3 v = vec3(dot(c, p.ccm[0].rgb), dot(c, p.ccm[1].rgb), dot(c, p.ccm[2].rgb));
    // Once two of the colours are clipped, or nearly so, the matrix would tint
    // what should be white.
    const mediump float two = (c.r + c.g + c.b - min(c.r, min(c.g, c.b))) * 0.5;
    const mediump vec3 result = mix(v, c, smoothstep(0.7, 1.0, two));
    const mediump float grey = dot(result, vec3(0.2126, 0.7152, 0.0722));
    const mediump float colour =
            clamp((around * p.veil.w - p.veil.g) * p.fade, 0.0, 1.0);
    const mediump vec3 mixed = mix(vec3(grey), result, colour);
    // Walls and clouds are no colours, and shadows are dark enough.
    const mediump float most = max(max(mixed.r, max(mixed.g, mixed.b)), 0.0);
    const mediump float range = most - min(mixed.r, min(mixed.g, mixed.b));
    const mediump float tint = clamp(4.0 * range / (most + 0.08) - 0.8, 0.0, 1.0);
    return sqrt(clamp(mixed * (1.0 - p.depth * tint), 0.0, 1.0));
}

mediump float t[48];  // the 8x6 samples around these pixels, each read once
mediump float mean;   // of them

// Repeats the blocks at the edges of the frame, which keeps the colour.
void load(ivec2 block) {
    const ivec2 last = p.frame / 2 - 1;
    mediump vec4 sum = vec4(0.0);
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 4; ++i) {
            const mediump vec4 v =
                    block_at(clamp(block + ivec2(i, j) - 1, ivec2(0), last));
            const int b = j * 16 + i * 2;
            t[b] = v.x;
            t[b + 1] = v.y;
            t[b + 8] = v.z;
            t[b + 9] = v.w;
            sum += v;
        }
    }
    mean = dot(sum, vec4(1.0 / 48.0));
}

#define S(dx, dy) t[(y + 2 + (dy)) * 8 + x + 2 + (dx)]

mediump vec3 pixel(int x, int y) {
    const mediump float detail = p.detail;
    const mediump float c = S(0, 0);
    const mediump float ns = S(0, -1) + S(0, 1), we = S(-1, 0) + S(1, 0);
    const mediump float ns2 = S(0, -2) + S(0, 2), we2 = S(-2, 0) + S(2, 0);
    const mediump float d = S(-1, -1) + S(1, -1) + S(-1, 1) + S(1, 1);
    const ivec2 block = (ivec2(x, y) + p.red) & 1;  // 0, 0 is red
    if (block.x == block.y) {
        const mediump float g = (ns + we) * 0.25 + detail * (4.0 * c - ns2 - we2) * 0.125;
        const mediump float o = d * 0.25 + detail * (6.0 * c - 1.5 * (ns2 + we2)) * 0.125;
        return block.x == 0 ? vec3(c, g, o) : vec3(o, g, c);
    }
    const mediump float h = we * 0.5 + detail * (5.0 * c - d - we2 + 0.5 * ns2) * 0.125;
    const mediump float v = ns * 0.5 + detail * (5.0 * c - d - ns2 + 0.5 * we2) * 0.125;
    return block.y == 0 ? vec3(h, c, v) : vec3(v, c, h);
}
