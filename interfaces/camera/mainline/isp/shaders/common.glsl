// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

// Shared by the passes; must match GpuIsp.cpp.
layout(push_constant) uniform Push {
    ivec2 frame;     // of the raw frame
    ivec2 origin;    // of the region, even
    ivec2 size;      // of the developed region
    ivec2 out_size;  // of the output
    int raw_stride;  // bytes
    int raw_offset;
    ivec2 red;       // position of red in the Bayer block
    int half_size;   // one pixel per Bayer block
    int y_stride;    // bytes, multiples of 4 like the offsets
    int uv_stride;
    int u_offset;
    int v_offset;
    float black;
    float gain[3];   // to linear 0-1
    float detail;    // 0: bilinear, 1: gradient corrected
    float saturation;
    float ccm[9];
} p;
