// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

// Bayer mosaic to RGB (Malvar-He-Cutler), and the colour correction matrix.

// kFromTemporal: the pass after the temporal one was left out. kFromHdr: for a merged
// image.
layout(constant_id = 0) const int kSource = 0;
const int kFromTemporal = 1, kFromHdr = 2;
layout(set = 2, binding = 2) uniform mediump sampler2D mosaic;
layout(set = 2, binding = 4) uniform mediump sampler2D denoised;
layout(set = 2, binding = 11) uniform mediump sampler2D small_merged;

mediump vec4 block_at(ivec2 block) {
    return kSource == kFromTemporal ? texelFetch(denoised, block, 0) : texelFetch(mosaic, block, 0);
}

// Brighter than white: less colour rather than another one. Nor does what is almost white
// get purple, as the edges of it do in most lenses.
vec3 fit(vec3 v) {
    const float purple = max(min(v.r, v.b) - v.g, 0.0);
    v.rb -= 0.8 * purple * smoothstep(0.35, 0.8, v.g);
    const float most = max(v.r, max(v.g, v.b));
    if (most <= 1.0) return v;
    const float light = min(dot(v, vec3(0.2126, 0.7152, 0.0722)), 1.0);
    return light + (v - light) * (1.0 - light) / (most - light);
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
    // Not in an HDR image, which is only cut off where it has been made grey.
    const mediump vec3 result = kSource == kFromHdr ? v : mix(v, c, smoothstep(0.7, 1.0, two));
    const mediump float grey = dot(result, vec3(0.2126, 0.7152, 0.0722));
    const mediump float colour =
            clamp((around * p.veil.w - p.veil.g) * p.fade, 0.0, 1.0);
    const mediump vec3 mixed = mix(vec3(grey), result, colour);
    // Walls and clouds are no colours, and shadows are dark enough.
    const mediump float most = max(max(mixed.r, max(mixed.g, mixed.b)), 0.0);
    const mediump float range = most - min(mixed.r, min(mixed.g, mixed.b));
    const mediump float tint = clamp(4.0 * range / (most + 0.08) - 0.8, 0.0, 1.0);
    const mediump vec3 deep = mixed * (1.0 - p.depth * tint);
    if (kSource == kFromHdr) return sqrt(clamp(fit(max(deep, 0.0)), 0.0, 1.0));
    return sqrt(clamp(deep, 0.0, 1.0));
}

mediump float t[48];  // the 8x6 samples around these pixels, each read once
mediump float mean;   // of them
vec3 tint;            // the colour of what is around them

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
    if (kSource == kFromHdr) {
        const int red = p.red.x + 2 * p.red.y;
        const vec2 at = clamp((vec2(block) + vec2(1.0, 0.5)) / float(kSmall),
                              vec2(p.work.xy) / float(kSmall) + 0.5,
                              vec2(p.work.zw) / float(kSmall) - 0.5);
        const vec4 v = textureLod(small_merged, at / vec2(textureSize(small_merged, 0)), 0.0);
        tint = max(vec3(v[red], 0.5 * (v[red ^ 1] + v[red ^ 2]), v[red ^ 3]), 1e-4);
    }
}

#define S(dx, dy) t[(y + 2 + (dy)) * 8 + x + 2 + (dx)]

// Close to edges between light and shadow, what is missing of a colour can not be told from
// its neighbours: takes that of everything around instead. An HDR image has a lot more
// contrast than others do.
mediump vec3 without_false_colour(mediump vec3 v, int x, int y) {
    const vec3 kLuminance = vec3(0.2126, 0.7152, 0.0722);
    const vec4 one = max(vec4(S(-1, 0), S(0, -1), S(-2, 0), S(0, -2)), 1e-4);
    const vec4 other = max(vec4(S(1, 0), S(0, 1), S(2, 0), S(0, 2)), 1e-4);
    const vec2 own = max(vec2(S(0, 0)), 1e-4);
    const vec4 across = abs(one - other) / (one + other);
    const vec4 beside = abs(vec4(one.zw, other.zw) - own.xyxy) /
                        (vec4(one.zw, other.zw) + own.xyxy);
    const float contrast = max(max(max(across.x, across.y), max(across.z, across.w)),
                               max(max(beside.x, beside.y), max(beside.z, beside.w)));
    const float share = smoothstep(0.15, 0.4, contrast);
    return mix(v, tint * (max(dot(v, kLuminance), 0.0) / dot(tint, kLuminance)), share);
}

// Next to what is a lot brighter than white, the details of one colour would take another one
// too far: stays close to what `a` to `d` are, which are samples of that.
mediump float limit(mediump float v, mediump float a, mediump float b, mediump float c,
                    mediump float d) {
    if (kSource != kFromHdr) return v;
    const mediump float low = min(min(a, b), min(c, d)), high = max(max(a, b), max(c, d));
    return clamp(v, min(low, 0.7 * low), max(high, 1.4 * high));
}

mediump vec3 interpolate(int x, int y) {
    const mediump float detail = p.detail;
    const mediump float c = S(0, 0);
    const mediump float ns = S(0, -1) + S(0, 1), we = S(-1, 0) + S(1, 0);
    const mediump float ns2 = S(0, -2) + S(0, 2), we2 = S(-2, 0) + S(2, 0);
    const mediump float d = S(-1, -1) + S(1, -1) + S(-1, 1) + S(1, 1);
    const ivec2 block = (ivec2(x, y) + p.red) & 1;  // 0, 0 is red
    if (block.x == block.y) {
        const mediump float g =
                limit((ns + we) * 0.25 + detail * (4.0 * c - ns2 - we2) * 0.125,
                      S(0, -1), S(0, 1), S(-1, 0), S(1, 0));
        const mediump float o =
                limit(d * 0.25 + detail * (6.0 * c - 1.5 * (ns2 + we2)) * 0.125,
                      S(-1, -1), S(1, -1), S(-1, 1), S(1, 1));
        return block.x == 0 ? vec3(c, g, o) : vec3(o, g, c);
    }
    const mediump float h = limit(we * 0.5 + detail * (5.0 * c - d - we2 + 0.5 * ns2) * 0.125,
                                  S(-1, 0), S(1, 0), S(-1, 0), S(1, 0));
    const mediump float v = limit(ns * 0.5 + detail * (5.0 * c - d - ns2 + 0.5 * we2) * 0.125,
                                  S(0, -1), S(0, 1), S(0, -1), S(0, 1));
    return block.y == 0 ? vec3(h, c, v) : vec3(v, c, h);
}

mediump vec3 pixel(int x, int y) {
    const mediump vec3 result = interpolate(x, y);
    return kSource == kFromHdr ? without_false_colour(result, x, y) : result;
}
