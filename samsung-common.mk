#
# SPDX-FileCopyrightText: The LineageOS Project
# SPDX-License-Identifier: Apache-2.0
#

# Inherit this from the device after mainline/common. Each APEX overrides the
# one of the same name without ".samsung" from hardware/mainline/common.
PRODUCT_SOONG_NAMESPACES += \
    hardware/mainline/samsung-common

PRODUCT_PACKAGES += \
    com.android.hardware.audio.mainline.samsung \
    com.android.hardware.camera.provider.mainline.samsung \
    com.android.hardware.vibrator.mainline.samsung
