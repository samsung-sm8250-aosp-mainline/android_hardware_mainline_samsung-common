# hardware/mainline/samsung-common

Audio, camera and vibrator HALs for Samsung devices running a mainline
Linux kernel. They are built next to
[hardware/mainline/common](https://github.com/me-cafebabe-aosp-mainline/android_hardware_mainline_common),
which provides the parts they share: check out both.

| Path | Differs from the original in |
|------|------------------------------|
| `interfaces/audio/mainline` | Voice call routing and volume |
| `interfaces/camera/mainline` | GPU ISP, 3A, tap to focus, HDR photos, high frame rates |
| `interfaces/vibrator/mainline` | Serialized effects |

## Using it

Check it out at `hardware/mainline/samsung-common` and add this to the
product makefile of the device:

```
$(call inherit-product, hardware/mainline/samsung-common/samsung-common.mk)
```

The APEXes override the ones of `hardware/mainline/common`, which stays
unmodified. Keep the usual `TARGET_*_HAL := mainline` values.

## Names

Modules end in `.samsung`, for example `camera_provider_mainline_test.samsung`.
Installed files, APEX names, services and properties are the same as in
`hardware/mainline/common`, so its SELinux policy applies.

`interfaces/audio/mainline/aidl`, the audio settings app and `libhwdb` are
used from `hardware/mainline/common`.

## Origin

The HALs are based on the ones of `hardware/mainline/common` by the
LineageOS Project, at commit `869eabcbea89`. This repository has a history
of its own, so carry fixes over by hand:

```
git -C ../common diff 869eabcbea89 -- interfaces/camera/mainline | git apply -3
```
