// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

// Shared by the passes; must match GpuIsp.cpp.
//
// Sizes and positions are in pixels of the raw frame, or in its Bayer blocks
// of 2x2 pixels. The images of the denoiser hold one block per texel, as
// linear light: (0, 0), (1, 0), (0, 1), (1, 1).
const int kLensWidth = 17, kLensHeight = 13;
const int kSmall = 4;   // blocks per pixel of the small images, each way
const int kTile = 16;   // pixels of the small images per motion vector
// Share of the most light two frames show up to which HDR compares them.
const float kComparable = 0.9;
const float kWorth = 128.0;  // see merge.comp
const int kLookSteps = 64;  // see HdrLook
const float kLookFirst = -11.0, kLookPerStop = 4.0;

layout(std140, set = 2, binding = 0) uniform Params {
    ivec2 frame;     // of the raw frame
    ivec2 origin;    // of the region, even
    ivec2 size;      // of the developed region
    ivec2 out_size;  // of the output
    ivec2 red;       // position of red in the Bayer block
    int raw_stride;  // bytes
    int raw_offset;
    int y_stride;    // bytes, multiples of 4 like the offsets
    int uv_stride;
    int u_offset;
    int v_offset;
    ivec4 work;      // blocks to denoise: left, top, right, bottom
    ivec4 old_work;  // the same of the previous frame
    int half_size;   // one pixel per Bayer block
    int has_history;
    float black;
    float max_count;  // frames to average
    vec4 gain;        // to linear 0-1, by position in the block
    vec4 regain;      // from the previous frame's gains to these
    vec4 shot;        // variance per signal, by position in the block
    vec4 read;        // variance in the dark
    float detail;     // 0: bilinear, 1: gradient corrected
    float saturation;
    float sharpen;
    float smoothing;  // spatial denoising, 0-1
    vec4 veil;        // light to take from red, green and blue, and how much to
                      // brighten before
    float fade;       // 1 / the brightness from which on colour is not just noise
    float limit;      // the most light a frame shows; more is white
    float ratio;      // HDR: how much more light an ordinary frame got than this one
    float depth;      // how much darker colours get than grey, in linear light
    float other_limit;  // HDR: limit and ratio of the reference
    float other_ratio;
    int single;       // HDR: the reference is one frame, not what was denoised
    int noisy;        // enough to make it hard to tell what moved
    vec4 other_shot;  // HDR: shot and read, of the reference
    vec4 other_read;
    vec4 ccm[3];      // rows
    vec4 tone[2];     // see curve() in scale.comp
    vec4 lens[kLensWidth * kLensHeight];  // by position in the block
    vec4 look[kLookSteps / 4];            // see HdrLook
} p;

// What to take from the samples of a block, which is brightened before.
vec4 veil_of_block() {
    vec4 veil = vec4(p.veil.g);
    veil[p.red.x + 2 * p.red.y] = p.veil.r;
    veil[3 - p.red.x - 2 * p.red.y] = p.veil.b;
    return veil;
}

// How bright a block looks, for HDR: a saturated colour more than its mean, as it
// is the brightest one that must not be cut off.
float brightness(vec4 v) {
    v = v * p.veil.w - veil_of_block();
    return 0.5 * (dot(v, vec4(0.25)) + max(max(v.x, v.y), max(v.z, v.w)));
}

// Where a block is in the lens image, whose outer texels are the edges of the
// sensor. Its modes show all of the width, and the middle of the height.
vec2 lens_uv(vec2 block) {
    const vec2 size = vec2(p.frame.xy);
    const vec2 at = vec2(2.0 * block.x / size.x,
                         0.5 + (2.0 * block.y - 0.5 * size.y) / (0.75 * size.x));
    return (at * vec2(kLensWidth - 1, kLensHeight - 1) + 0.5) / vec2(kLensWidth, kLensHeight);
}
