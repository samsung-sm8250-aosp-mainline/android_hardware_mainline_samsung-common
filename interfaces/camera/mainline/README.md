# Mainline camera HAL

`android.hardware.camera.provider` (AIDL V4) HAL for devices running a
mainline Linux kernel. It turns V4L2 video capture devices into Android
cameras: USB (UVC) webcams, USB HDMI capture cards and other V4L2 capture
devices that deliver processed images, on phones, tablets, laptops and
generic x86 devices alike, without per-device configuration.

It registers `ICameraProvider/internal/0` and handles both internal (built-in,
front / back facing) and external (hotpluggable) cameras.

## Status

Verification status, known issues and what is left: `TODO.md`.

| Feature                                   | State |
|-------------------------------------------|-------|
| Discovery and hotplug of capture nodes    | done |
| Camera devices (characteristics, templates, stream combination queries) | done |
| Capture sessions, YUV and RGBA outputs    | done |
| JPEG outputs with EXIF and thumbnail      | done |
| Sensors behind a media controller pipeline (Qualcomm CAMSS, vimc, ...) delivering processed images | done |
| Flash and torch (LED class devices, V4L2 flash sub-devices) | done, strobe when the driver has one |
| Raw Bayer sensors (software ISP)          | done, basic on the CPU, with noise reduction and lens correction on the GPU |

## Packaging

Everything ships in the vendor APEX `com.android.hardware.camera.provider.mainline.samsung`
(APEX manifest name `com.android.hardware.camera.provider`):

* `bin/hw/android.hardware.camera.provider-service.mainline`, run as the init
  service `vendor.camera.provider-mainline` (user `cameraserver`, group
  `camera`),
* its init script and VINTF fragment (`ICameraProvider/internal/0`, version 4).

The service runs in the `hal_camera_default` SELinux domain. Besides what
AOSP grants camera HALs (`/dev/video*`), it needs to read its
`vendor.camera.*` properties and list and watch `/dev` (hotplug);
`device/mainline/common/sepolicy/vendor/hal_camera_default.te` has these.

It also reads sysfs where it may: the parent device of a video node, and the
USB vendor / product ID and `removable` attribute of USB cameras. Generic
sysfs can not be labelled narrowly across platforms, so the policy does not
grant this. Without it, capture nodes are grouped by bus_info and card name
instead of by parent device, and the camera hwdb and the built-in USB port
detection do not apply; firmware orientation / rotation (V4L2 controls) and
properties work regardless.

Install only one camera provider HAL: this HAL also handles external cameras,
so it must not be combined with the AOSP external camera provider either.

## Building

With `device/mainline/common`:

```makefile
TARGET_CAMERA_PROVIDER_HAL := mainline
```

which installs the APEX and the camera hwdb (see below), and refuses to be
combined with `TARGET_EXTERNAL_CAMERA_PROVIDER_HAL`. Otherwise:

```makefile
PRODUCT_PACKAGES += com.android.hardware.camera.provider.mainline.samsung
```

Soong config variables (namespace `camera_hal_mainline`):

| Variable                       | Type | Purpose |
|--------------------------------|------|---------|
| `run_as_root`                  | bool | Run the service as root, so that no device node permissions are needed (development only) |
| `include_all_permission_xmls`  | bool | Ship the feature XMLs of every kind of camera the HAL can provide: `android.hardware.camera` (back), `.front` and `.external` |

The feature XMLs claim what the device has, not what the HAL can do. Without
`include_all_permission_xmls`, the product installs the ones matching its
cameras itself. With it, a device that lacks a claimed facing makes CameraX
based apps (such as Aperture) wait about 5 s on a cold start, and crash if
switched to video before they are ready. No XML claims autofocus or a capability level above `LIMITED`,
as the HAL does not provide them. AOSP has no feature XML for a flash alone
(`android.hardware.camera.flash-autofocus` claims autofocus as well).

Example:

```makefile
$(call soong_config_set_bool,camera_hal_mainline,run_as_root,true)
$(call soong_config_set_bool,camera_hal_mainline,include_all_permission_xmls,true)
```

## Camera discovery

Cameras come from two places: camera sensors behind media controllers
(`/dev/mediaN`), and plain capture nodes (`/dev/videoN`).

### Sensors behind a media controller

Every entity with the function `MEDIA_ENT_F_CAM_SENSOR` is a camera candidate
(Qualcomm CAMSS, vimc, ...). From its source pad, every path of data links
that are or can be enabled is followed through the pipeline stages (sub-devices
with a `/dev/v4l-subdevN` node) to a video node. A path delivers the formats
the video node offers (`VIDIOC_ENUM_FMT` with the media bus code) for:

* the sensor's processed (YUV / RGB) media bus codes, when no stage converts,
* the processed source codes of the first converting stage
  (`MEDIA_ENT_F_PROC_VIDEO_PIXEL_ENC_CONV` / `_ISP`, e.g. a debayer), when
  one does,

with the sensor's frame sizes and intervals. The sensor's active media-bus
format is tried first. If it is a Bayer format, the other Bayer orders are
ignored so the wrong color filter order is not exposed; remaining non-Bayer
codes are kept, so paths that use another format (for example JPEG still
capture) stay visible. The path with the most formats wins, then the shortest,
then the one with the most links enabled already.
Sensors with raw Bayer data only (e.g. behind Qualcomm CAMSS), and no
converting stage, are captured raw from a path without one, in a format the
[software ISP](#software-isp) reads (8, 10 or 12 bit, MIPI packed or not).
With `software_isp` off they are logged and skipped.

Before streaming, the session enables the path's links (disabling other links
into the same sink pads), and sets the formats from the sensor through every
stage: each stage's sink gets what the previous stage sends, its source the
same (or the converted code). The sensor sets the frame interval and carries
the camera controls (AE / AWB lock, firmware orientation and rotation).
Sensors of one media device share its stages, so the framework is told
(resource cost) that only one of them can be open at a time.

A sensor wired to a camera interface is built in: such cameras are internal
unless a property or the firmware orientation says otherwise.

### Plain capture nodes

Every `/dev/videoN` node is opened and classified:

* Nodes without video capture, memory to memory devices (codecs), output
  devices and nodes without streaming I/O are ignored. UVC metadata nodes
  are ignored this way.
* Nodes whose input has to be configured through the media controller
  (`V4L2_CAP_IO_MC`) are left to their media device (see above).
* Of the remaining nodes, those offering at least one pixel format the HAL can
  convert become cameras: packed and planar YUV, RGB, grey and MJPEG / JPEG.
  Nodes with raw Bayer formats only go through the
  [software ISP](#software-isp) (or are skipped with `software_isp` off).
* All capture nodes of one device (same parent in sysfs, e.g. the USB
  interface of a UVC camera, or same bus_info and card name when sysfs is not
  readable) form one camera; the lowest numbered node is used.

`/dev` is watched with inotify, so cameras can come and go at any time. Nodes
that can not be opened yet because ueventd has not applied their permissions
are retried. The HAL starts fine without any camera.

### Camera IDs

Internal cameras get the IDs `0`, `1`, ..., external cameras IDs from
`external_id_offset` (default `100`) on. IDs are handed out in a stable order
(by the sysfs path of the device), not in probe order. A camera that is
replugged into the same port gets its previous ID back as long as no other
camera took it.

The framework reads the list of internal cameras once, when the provider
registers. Set `wait_internal_count` if some internal camera probes late.

### Internal and external cameras

An internal camera is listed at boot, faces front or back and reports the
hardware level `LIMITED`; an external one is announced when it appears, faces
"external" and reports the hardware level `EXTERNAL`. Back facing internal
cameras get the lower IDs.

Where a camera is, is decided from the most to the least authoritative
source:

| | Internal / external | Facing (internal cameras) | Rotation (`SENSOR_ORIENTATION`) |
|---|---|---|---|
| 1 | per-device `internal` property | per-device `facing` property | per-device `rotation` property |
| 2 | firmware: `V4L2_CID_CAMERA_ORIENTATION` (device tree `orientation`, ACPI `_PLD`) front / back = internal, external = external | firmware: `V4L2_CID_CAMERA_ORIENTATION` | firmware: `V4L2_CID_CAMERA_SENSOR_ROTATION` (device tree `rotation`), converted to Android's clockwise angle |
| 3 | camera sensor behind a media controller = internal | camera hwdb `ID_CAMERA_DIRECTION` | 0 |
| 4 | USB port: built in (`removable` = `fixed`, from ACPI or the hub descriptor) = internal, `removable` = external | built-in USB camera: front, like the one above a laptop screen | |
| 5 | `default_internal` (default: external) | with `facing_by_resolution`: of the remaining internal cameras, the one with the smallest resolution faces front | |
| 6 | | back | |

For sensors behind a media controller the firmware controls are read from
the sensor's sub-device.

The log shows the decision and where it came from for every camera.

Infrared cameras (camera hwdb `ID_INFRARED_CAMERA=1`, e.g. for face unlock)
are skipped, unless `include_ir` is set or the camera's `enabled` property is
`true`.

### Camera hwdb

The HAL reads the systemd compatible camera hardware database
(`hwdb.d/70-cameras.hwdb`), which maps USB cameras, by vendor and product ID
and their V4L2 name, to their direction and whether they are infrared
cameras. It is read, later entries winning, from
`/vendor/etc/camera/hwdb.d/*.hwdb`, `/odm/etc/camera/hwdb.d/*.hwdb` and the
legacy locations `/vendor/etc/hwdb.d/70-cameras.hwdb` and
`/odm/etc/hwdb.d/70-cameras.hwdb`. Parsing is done by `libhwdb`
(`hardware/mainline/common/libraries/libhwdb`), with lookup keys built like
systemd's `70-camera.rules`:

```
camera:usb:v<vendor ID>p<product ID>:name:<name attribute>:
```

The module `70-cameras.hwdb` (`vendor/mainline/configs/hwdb.d`, imported from
systemd) installs it to `/vendor/etc/hwdb.d/`.

## Camera characteristics

Everything is derived from what the capture node offers:

* Output sizes are the capture sizes of all usable formats, plus 1920x1080,
  1440x1080, 1280x720, 640x480, 320x240 and 176x144 where they fit into the largest one.
  Every output size is offered as `PRIVATE`, `YUV_420_888` and `JPEG`, with the
  shortest frame duration of the capture modes that contain it. An output is
  produced by center cropping a capture frame to its aspect ratio and scaling
  it down.
* A session has at most two processed (`PRIVATE` / `YUV_420_888`) streams and
  one `JPEG` stream, all fed from one capture mode. The mode is picked per
  session: the fastest up to 30 fps, then the smallest that contains every
  stream, then uncompressed over MJPEG, then native over emulated formats.
* AE target fps ranges: a fixed range for every frame rate the device offers,
  plus variable ones from 15 fps up to at most 60 fps. Advertised rates are
  capped at 60 fps (30 fps above 1080p), or at 120 fps (30 fps above 2160p)
  with the ISP [on the GPU](#on-the-gpu).
* The active array is the largest capture size. For raw Bayer sensors it is the
  tallest shape instead, as their 16:9 modes lack the top and bottom of the
  field of view, however many pixels they have.
* Raw Bayer sensors also offer one `RAW_SENSOR` stream at the size of the
  active array, with CFA, white/black level and nominal sensitivity/exposure
  metadata. DNG uses nominal linear sRGB primaries and D65 until sensor
  calibration is available.
* Internal raw Bayer sensors that reach 20 fps at the size of the active array
  with the ISP on the GPU have the capability `BURST_CAPTURE`: settings show
  in the picture at most 4 frames later. It also tells apps that a preview
  works together with a video of the whole sensor, which is larger than any
  recording profile.
* Digital zoom up to 4x, center crop only.
* Autofocus with one AF region where the sensor has a lens (VCM), otherwise
  fixed focus. One AE region with the software ISP. Exposure compensation of
  +-3 EV in steps of 1/6 EV. No manual sensor or post processing controls.
* Sensors behind a media controller with the ISP on the GPU have the scene mode
  `HDR`, see [HDR photos](#hdr-photos).
* With a flash (see [Flash and torch](#flash-and-torch)): `FLASH_INFO_AVAILABLE`,
  the AE modes `ON_AUTO_FLASH` and `ON_ALWAYS_FLASH`, and torch strength
  levels when the LEDs have more than one.
* V4L2 does not describe optics. Focal length, aperture and physical sensor
  size are nominal values of a typical webcam (3.6 mm wide sensor, 70 degree
  horizontal field of view, f/2.0); they only affect field of view
  calculations in apps.
* `SENSOR_ORIENTATION` is 0 for external cameras (see above for internal
  ones).
* With `advertise_rgb`, every output size is also offered as `RGBA_8888`.

## Capture sessions

A session streams from the capture node in the mode picked for its stream
configuration and processes one request per captured frame, in order, on its
own thread:

* Every frame is converted to I420 once (packed / planar / semi-planar YUV,
  RGB and grey with libyuv, MJPEG with libyuv's libjpeg based decoder), then
  center cropped to the zoom region and each output's aspect ratio and scaled
  into the output buffers. Frames the driver flags as corrupt or that fail to
  decode are skipped.
* `PRIVATE` streams get `YUV_420_888` buffers, or `RGBA_8888` ones with
  `prefer_rgb` unless they feed a video encoder.
* JPEG outputs are encoded with libjpeg(-turbo) from the same frame, in full
  range, with EXIF data (make and model, date, orientation, GPS, focal length,
  aperture, ...) generated by the AOSP camera helper library and a thumbnail
  of the requested size. JPEG and thumbnail pixels are rotated according to
  `ANDROID_JPEG_ORIENTATION`, with the EXIF orientation reset to normal.
* The frame interval follows the upper end of the AE target fps range; a
  fixed range also turns off the device's `exposure_auto_priority`, so that
  auto exposure keeps the frame rate. Changing the frame interval restarts
  streaming.
* AE and AWB locks use `V4L2_CID_3A_LOCK`, or freeze the automatic exposure /
  white balance by switching to manual mode with the current value. Power
  line frequency (antibanding) is set to automatic where the device offers it.
  AE and AWB report converged (or locked), with the software ISP AE also
  reports searching. Cameras with a flash run a short precapture sequence, see
  below.
* Autofocus looks for the most contrast. The lens moves through its range
  without stopping, a step with every frame (but not more often than every
  10 ms), and each frame counts for where the lens was while the AF region was
  exposed. Then it goes back past the sharpest position in smaller steps, and
  there, which takes about half a second at any frame rate. At the ends of the
  range it takes more contrast to report focus. With nothing to focus on, the
  lens goes to the default value of `V4L2_CID_FOCUS_ABSOLUTE`, which should be
  infinity. Scans that continuous AF starts wait for AE, those that the user asks
  for do not. With the software ISP the sharpness is measured in the raw frame:
  the two greens of a Bayer block show the same details but different noise.
  In continuous modes it starts over when the scene changes.
* The `BLACK` and `SOLID_COLOR` test patterns output black frames, JPEGs
  included (camera privacy mode); `SOLID_COLOR` ignores the requested color.
* Timestamps are the driver's frame timestamps converted to
  `CLOCK_BOOTTIME`.
* A device that disappears while streaming ends the session with
  `ERROR_DEVICE`.

## Software ISP

Raw Bayer capture modes are processed on the CPU, frame by frame:

1. Black level (per-device `black_level`, by default 16 at 8 bit, i.e. 64 at
   10 bit, as on most sensors), white balance and digital gain, and the tone
   curve (by default the gamma of sRGB), in one lookup table per Bayer colour.
   With a colour correction matrix the table is linear instead.
2. Bilinear demosaicing with directional green interpolation for stills,
   then the colour correction matrix in the linear domain and the tone curve,
   when `ccm` is set or the `tuning` has matrices.
3. RGB to I420 (BT.601), with 25% extra saturation when there is no colour
   correction matrix.

The frame is processed in strips on up to six threads. Only the part that is
visible with the current zoom is processed, and with half the resolution (one
pixel per 2x2 block) when no output of the request needs more, which is the
usual case for preview. Statistics still come from the whole frame.

Still captures soften highlights and apply gain-dependent noise reduction
and sharpening. Lens shading remains uncorrected on the CPU. Statistics of
every frame (mean per colour, clipped samples, block luminance histogram)
drive:

* auto white balance: with `white` in the `tuning`, the mean of those parts of
  the image that have about the colour of a real light, so that a green or
  purple thing does not count. The brightness tells daylight from lamps. Without
  anything white the last result stays. Otherwise gray world over unclipped
  blocks, clamped to the illuminant locus. Both are smoothed;
* auto exposure: towards the configured center-weighted luminance, or that of
  the AE region, with highlight protection (which leaves at least half of the
  target, and does not apply to an AE region), with the sensor's
  `V4L2_CID_EXPOSURE` first (within the current frame length, so the frame rate
  is kept), then `V4L2_CID_ANALOGUE_GAIN` (or `V4L2_CID_GAIN`, taking its
  minimum as 1x), then up to 4x digital gain. From 2x digital gain or 16x in
  total on, frames get longer through `V4L2_CID_VBLANK`, down to the lower end
  of the AE target fps range. Above 4x gain, the target gets lower by up to a
  third. Without such controls, only digital gain is used;
* the black point: up to 2% of light that covers the whole image, which mostly
  comes from the lens, is removed.

AE gets to its target gradually, within about half a second, and ignores
changes of less than 0.2 EV. Exposure compensation applies at once, also while
AE is locked. A sensor applies what it is told two or three frames later: which
frame shows it follows from the time it was told, the frame duration and the
readout time, so that digital gain changes with the very same frame.

Exposure times are multiples of the period of mains powered light, 1/120 s, or
1/100 s once the image shows bands that move like those of 50 Hz mains. When a
frame is too short for one period, as at 120 fps, bands can not be avoided.

AE and AWB locks freeze them. Capture modes are picked as for other cameras,
so preview usually runs from a binned mode; full resolution still captures
take correspondingly longer.

### On the GPU

With the `gpu_isp` property, frames are processed by Vulkan compute shaders
instead (`isp/shaders/`). This is what makes 60 fps possible: the image has to
be ready within 16 ms. They also do more, for video and stills alike:

1. `unpack`: black level, lens shading, white balance and gain, into an image
   with one texel per Bayer block, as linear light. Noise below the black level
   is kept until the end, as cutting it off would tint the dark.
2. `motion`: how every tile of 128x128 pixels moved since the previous frame,
   and `level`: how much the exposure of the sensor changed. A tile that moves
   in another way than those around it does like these.
3. `temporal`: averages every block with the same spot of the previous 4 to 16
   frames, as long as the difference is not more than the noise of the sensor
   explains.
4. `spatial`: smooths the noise that is left, colour more than brightness,
   sharpens, and replaces defective pixels, and those for phase detection.
5. `develop` and `scale`, or both in one as `direct`: demosaicing, colour
   correction, tone curve and output as I420 of any size. Where colour would be
   nothing but noise, it fades to grey.

In the dark, noise hides what moves: things would leave a trail, and a camera in
the hand would smear everything. So from 12 frames to average on, a few tiles
first look for motion much further around, `temporal` also compares the means of
about 16x16 blocks, and `spatial` smooths more where there are only a few frames
yet. This takes up to 2 ms for 2160p, so it is only done along with the full
spatial pass (see below).

A still is made like the frames of the preview, so it has the average of those
before it, unless it needs another capture mode.

* The Vulkan driver of the device (`vulkan.<ro.hardware.vulkan>.so`) is loaded
  directly, as `libvulkan.so` is not available to a vendor APEX. It has to be
  able to import dma-bufs, and the capture driver to export them. If anything
  is missing or fails, the CPU takes over.
* Packing formats the shaders do not know remain on the CPU, as do the
  statistics.
* If frames take more than 80% of the time there is, the spatial pass looks at
  half as many blocks; if that does not suffice it is left out, for as long as
  the mode does not change. This happens with the largest modes. Beyond 60 fps
  the motion and temporal passes can go as well, e.g. for 2160p at 120 fps.
* For an output slightly smaller than the mode, such as 3840 of 4032 pixels, up
  to 3% are cut off at each edge. That is faster than scaling, and sharper.
* A mode may be enlarged by up to 25% per side for an output that no mode is
  large and fast enough for, e.g. 3264x1836 at 60 fps to 3840x2160.
  Standard sizes that are too large for every mode, but not by more than that,
  are offered for video too, e.g. 3840x2160 with a sensor of 3264x2448. Photos
  stay at what the sensor has.
* The GPU slows down whenever it waits for a frame, and then misses the next
  one. `gpu_devfreq` keeps it at its highest clock while the camera streams.
* The service needs access to the GPU (`gpu_device`), and to `min_freq` for
  `gpu_devfreq`.

### HDR photos

A still capture with the scene mode `HDR` (and the control mode
`USE_SCENE_MODE`) is merged from 8 raw frames, and up to 10 in the dark:

1. The first image is an ordinary still, and the result if anything goes wrong.
2. `HdrPlan` picks the exposures. Where an ordinary frame is too bright for the
   sensor, the next ones get -4, -3 and -2 EV. The longest of them that shows all
   of the light is the reference: the photo shows what it does. Two more follow
   that are as short as the light needs, and the rest gets +2 and +1 EV for the
   shadows. The longer ones are only longer as far as the frame rate allows for
   it, and never use more gain: in the dark they just have less noise together.
   Without anything too bright all of them are for the noise.
3. `merge`: every frame, and what the preview left of its denoised image, is
   aligned to the reference by tiles of 128x128 pixels. What moved, or is too
   bright for the exposure, does not count. The rest is averaged by how little
   noise it has. As nothing is cut off in the reference, edges and moving things
   in front of the sky leave no holes in it, but only a little more noise.
4. `HdrLook` finds out how to show that on an ordinary screen, from a small
   version of it. Its curves are those of Samsung's own camera on this
   generation of devices: the more contrast there is, the brighter the middle
   gets compared with the highlights, while what is black stays so. A guided
   filter keeps this from making halos around edges. `spatial` applies it, to
   every sample where it is in its block, so that edges do not get a colour.
5. `develop` or `direct` make colours that are too bright for the screen paler
   instead of cutting them off, and leave out those that only come from the
   strong contrast at an edge.

When the sensor is told to change the exposure does not say for sure which frame
shows it first. `Isp3A` has a guess, and `SoftIsp::MeasureLight()` compares each
frame with the ordinary one: that counts if they differ. Defects of the sensor are
removed from every raw frame, as a short exposure shows them the most.

It takes as long as the sensor needs for these frames and a few more, up to 1 s
in the dark, in which the preview stands still. An image without anything too
bright stays as it is, apart from less noise. Photos with the flash and those
with a `RAW_SENSOR` output are not merged. The AE and AF modes of the request
stay in use, whatever `ANDROID_CONTROL_SCENE_MODE_OVERRIDES` says.

### Calibration

`tuning` names a text file with what is known about the sensor and its lens.
Everything in it is optional, `#` starts a comment. Without it the image is
neutral, and noise reduction assumes an average sensor.

| Line | Meaning |
|------|---------|
| `black <gain> <level>` | Black level at 10 bit, at this analogue gain; interpolated in between. |
| `noise <shot> <read> <floor> <width>` | The variance of a sample at 10 bit is `shot * gain * signal + read * gain^2 + floor`, in the mode of this width. Others are expected to bin or split these pixels. |
| `matrix <from> <to> <9 numbers>` | Row-major colour correction matrix for white-balanced linear RGB, for a range of colour temperatures in Kelvin; interpolated between the ranges, which have to be in order. Rows sum to 1. |
| `matrix_dark <9 numbers>` | The same with a lot of gain: takes over between 8x and 16x. |
| `tone <7 numbers>` | Tone curve. With `x` as the square root of linear light, it is `(t0 x + t1 x^2 + t2 x^3 + t3 x^4) / (1 + t4 x + t5 x^2 + t6 x^3)`. |
| `lens <red\|green\|blue> <from> <to> <221 numbers>` | Gains against lens shading, 17 in each of 13 rows from the top left to the bottom right of the 4:3 field of view, for a range of colour temperatures. Modes are expected to show its whole width, and the middle of its height. |
| `white <temperature> <red/green> <blue/green>` | What the sensor makes of white in light of this colour temperature, from cold to warm, at least two of them. |
| `saturation <factor>` | Colour on top of the matrix, 0 to 2, 1 for none. Goes away with a lot of gain. |
| `depth <share>` | How much darker colours look than grey of the same brightness, 0 to 0.5, 0 for not at all. Goes away with a lot of gain. Only on the GPU. |
| `readout <height> <fps> <ms>` | Time to read all rows of modes with this height, up to this frame rate, for sensors that take longer than frame length and blanking tell. |
| `lens_dark <exponent>` | Power of these gains that remains with a lot of gain, 0 to 1. |

After changing a shader run `isp/shaders/generate.sh`, which needs `glslc`.

## Flash and torch

A camera's flash is one or more LEDs switched together (e.g. the two LEDs of
a dual tone flash). They come from, in this order:

1. the per-device property `flash_led`: LED class device names, or `none`;
2. V4L2 flash sub-devices linked to the camera's sensor in the media graph
   (an ancillary link, from the sensor's `flash-leds` in the device tree);
3. when neither applies to any camera: every LED class device whose name
   says flash or torch (`white:flash`, `led:torch_0`, ...) goes to the first
   internal back camera.

Mainline flash drivers (`leds-qcom-flash`, `leds-qcom-flash-v1`, ...)
register an LED class device; the HAL sets its `brightness` (levels up to
`max_brightness`). V4L2 flash sub-devices are driven in torch mode with
`V4L2_CID_FLASH_TORCH_INTENSITY` steps as levels; the HAL keeps them open, which
disables the LED's sysfs interface.

* The torch (`setTorchMode()`, strength levels) works while the camera is
  closed, and becomes unavailable (and off) while it is open. Status changes
  are reported to the framework.
* Still captures fire the hardware strobe (`flash_brightness` when available,
  `flash_timeout`/`flash_strobe`, or the V4L2 flash controls) for 400 ms
  when the driver exposes one, and capture a frame that started at least
  150 ms after it fired, while AE adapts to the lit frames. Without a
  strobe the LEDs are lit at full torch brightness instead:
  * `FLASH_MODE_TORCH` lights them while requested, `FLASH_MODE_SINGLE` for
    the request's frame.
  * With `AE_MODE_ON_ALWAYS_FLASH` / `ON_AUTO_FLASH`, still captures fire the
    flash (always, or when the preview is dark: mean luma below 60 of 255, and
    the sensor is short of light, not just facing a bright window);
    `AE_STATE` is `FLASH_REQUIRED` while it is dark. A precapture trigger
    lights the LEDs ahead (pre-flash, `AE_STATE_PRECAPTURE` for 500 ms), so
    that the camera's auto exposure adapts; they stay lit up to 3 s waiting
    for the still capture.
* Device side: the LEDs' sysfs attributes have to be writable by the HAL's
  user (`ueventd.rc`) and labelled for it (SELinux). The `device/mainline/common`
  tree does both for LEDs named `*:flash*` / `*:torch*`.

## Properties

All keys start with `vendor.camera.`. They are read once when the HAL starts;
per-device keys when the device is discovered.

| Key                    | Type | Default | Meaning |
|------------------------|------|---------|---------|
| `default_internal`     | bool | `false` | Treat cameras as internal unless something says otherwise. |
| `wait_internal_count`  | int  | `0`     | Number of internal cameras to wait for before registering the provider (max 64). |
| `wait_internal_ms`     | int  | `10000` | Maximum time to wait for them (max 60000). |
| `external_id_offset`   | int  | `100`   | First camera ID of external cameras. |
| `facing_by_resolution` | bool | `false` | Of the internal cameras whose facing nothing else determines, the one with the smallest resolution faces front, the others back. |
| `include_ir`           | bool | `false` | Also use infrared cameras. |
| `prefer_rgb`           | bool | `false` | Write RGBA 8888 instead of YUV into `PRIVATE` streams that do not feed a video encoder, for GPU consumers that handle YUV buffers badly. |
| `advertise_rgb`        | bool | `false` | Also offer RGBA 8888 output streams. Not a format camera apps expect; some CTS tests fail with it. |
| `software_isp`         | bool | `true`  | Use raw Bayer only cameras through the software ISP; `false` skips them. |
| `gpu_isp`              | bool | `false` | Run the software ISP on the GPU, see [below](#on-the-gpu). |
| `gpu_devfreq`          | string | empty | Directory of the GPU in `/sys/class/devfreq`. With `gpu_isp`, the GPU stays at its highest clock while a raw Bayer sensor streams; the service has to be able to write its `min_freq`. |
| `mbus_jpeg`            | bool | `true`  | Offer the JPEG media bus code of media controller sensors as a capture format; `false` when it is a still capture that cannot stream. |
| `log.verbose`          | bool | `false` | VERBOSE instead of DEBUG logging. |

### Per-device properties

`vendor.camera.device.<selector>.<key>`, where `<selector>` is any of the
following, most specific first. For every key the most specific selector that
sets it wins.

| Selector       | Example |
|----------------|---------|
| node name      | `video0` |
| bus_info       | `usb-0000:00:14_0-6` |
| USB ID         | `usb:046d:082d` |
| card name      | `HD_Pro_Webcam_C920` |

For a sensor behind a media controller:

| Selector       | Example |
|----------------|---------|
| sensor entity  | `ov5675_2-0036` |
| sensor model   | `ov5675` |

Characters other than `[0-9A-Za-z]`, `:`, `@` and `-` are replaced by `_`,
including dots. The HAL logs the selectors of every camera it finds:

```
adb logcat -s MainlineCamera_Discovery
```

| Key        | Type | Meaning |
|------------|------|---------|
| `enabled`  | bool | `false` ignores the device, `true` uses it even if it is an infrared camera. |
| `internal` | bool | Internal (`true`) or external (`false`) camera. |
| `facing`   | string | `back` (or `rear`) / `front`, for internal cameras. |
| `rotation` | int  | `ANDROID_SENSOR_ORIENTATION` of an internal camera: clockwise rotation (0, 90, 180, 270) that makes the image upright on the display in its natural orientation. |
| `prefer_rgb` | bool | Overrides the global `prefer_rgb`. |
| `advertise_rgb` | bool | Overrides the global `advertise_rgb`. |
| `ae_target_percent` | int | Mean linear luminance for software auto exposure, in percent (1–100, default 24). |
| `black_level` | int | Black level of a raw Bayer sensor in its bit depth (e.g. `64` of 1023 at 10 bit), for the software ISP. |
| `ccm` | string | Row-major 3x3 colour correction matrix for white-balanced linear RGB, nine comma-separated numbers, rows summing to about 1, for the software ISP. |
| `tuning` | string | Path of the [calibration](#calibration) of the sensor, for the software ISP. `black_level` and `ccm` take precedence. |
| `order`    | int  | Camera ID sort key per facing, lower = lower ID (default 1000); set main camera lowest. |
| `flash_led` | string | The camera's flash LEDs: comma separated LED class device names (`white:flash,yellow:flash`), or `none`. Setting it on any camera turns off the automatic assignment. |

Example: `setprop vendor.camera.device.usb:046d:082d.internal true`

## Testing

Unit tests (on the device). They cover discovery, the media pipeline, the
request pipeline and the flash against fake devices:

```
atest camera_provider_mainline_test.samsung
```

The HAL against the framework's expectations:

```
atest VtsAidlHalCameraProvider_TargetTest
atest CtsCameraTestCases
```

Properties are read when the service starts (per-device ones when a camera
appears); restart it after changing them:

```
adb shell setprop vendor.camera.log.verbose true
adb shell stop vendor.camera.provider-mainline
adb shell start vendor.camera.provider-mainline
adb logcat -s MainlineCamera_Discovery MainlineCamera_Provider MainlineCamera_Session
```

### Without camera hardware

The kernel's test drivers (`CONFIG_V4L_TEST_DRIVERS`) make cameras out of
thin air:

* `vivid` (`CONFIG_VIDEO_VIVID`) creates plain capture nodes, like a USB
  camera without the USB. One webcam-like capture node:

  ```
  adb shell modprobe vivid node_types=0x1 num_inputs=1 input_types=0x0
  ```

  It has no USB port or firmware placement, so it comes up as an external
  camera; `vendor.camera.default_internal` or its per-device `internal`
  property (selector `vivid`, see the discovery log) makes it internal.
* `vimc` (`CONFIG_VIDEO_VIMC`) creates a media controller pipeline like a
  phone's: "Sensor A" and "Sensor B" feed raw Bayer through "Debayer A/B"
  and a "Scaler" to "RGB/YUV Capture", next to "Raw Capture 0/1".

  ```
  adb shell modprobe vimc
  ```

  Both sensors become internal cameras captured through the debayer; the
  raw capture nodes are not used. Only one of them can be open at a time.

Removing the module (`rmmod vivid`) unplugs its cameras, which exercises the
hotplug path.

### Flash without a flash LED

Any LED class device can stand in for a flash: set the `flash_led` property
of an internal camera to its name (`ls /sys/class/leds`), e.g. a keyboard
LED on a laptop or the vivid camera marked internal. Outside the `*:flash*`
/ `*:torch*` names it is not writable by the HAL's user; use `run_as_root`
(and permissive SELinux) for that. The torch tile in quick settings then
drives it, and flash captures light it.
