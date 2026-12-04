# Camera optical specifications

Use this reference to set up the first Gazebo views. **Published** values describe the product or sensor. **Nominal** values are estimates for the listed raster and field of view. Confirm the hardware revision, video mode, and camera position before assigning a profile to the rover.

## Arducam B0292 USB autofocus

The DigiKey link identifies Arducam part **B0292**. Arducam's current comparison table labels the standard version **B0292-1** and lists a separate HDR version, B029202. The values below are for the standard camera. [DigiKey part listing](https://www.digikey.com/en/products/detail/arducam/B0292/19116503) · [Arducam product specifications](https://www.arducam.com/arducam-usb-autofocus-imx219-b0292.html)

| Property | Published value |
| --- | --- |
| Sensor | Sony IMX219, 1/4-inch optical format, color Bayer, rolling shutter |
| Active sensor raster and pixel pitch | 3280 × 2464, 1.12 µm square pixels |
| Full USB image | 3264 × 2448 |
| Lens | Stock autofocus lens, 2.96 mm effective focal length, f/2.0 in Arducam's B0292-1 table |
| Field of view | 60° horizontal, 47° vertical, 72° diagonal |
| Focus range | Current B0292-1 table lists 10 cm to infinity. The older B0292 datasheet lists 4 cm to infinity. |
| Spectral response | Integral 650 nm IR-cut filter in the current product table. Sony publishes RGB response curves for the bare sensor in figure 45. |
| Video formats and rates | USB 2.0 UVC, MJPG or YUY2. Current standard table lists MJPG at 15 fps for 3264 × 2448 and 2592 × 1944, and 30 fps for 1920 × 1080, 1280 × 720, and 640 × 480. It lists 10 fps for 640 × 480 and 320 × 240 in its YUV row. The older sheet lists YUY2 at 15 fps for 1280 × 720 and 20 fps for 640 × 480. |
| Image controls | Auto and manual focus, exposure, and white balance, plus brightness, contrast, saturation, and gain in the current table. The standard version has no HDR mode listed. |

The conflicting focus and YUV values remain revision-dependent or unconfirmed. Get the active mode from the actual USB unit before locking the Gazebo profile. [Arducam B0292 datasheet, p. 3](https://www.welectron.com/mediafiles/productimg/arducam/Amazon/B0292_8MP_IMX219_Autofocus_USB_Camera_Datasheet.pdf#page=3) · [Sony IMX219 sensor datasheet](https://cdn.arducam.com/downloads/modules/RaspberryPi_camera/IMX219DS.PDF)

## AndyMark ArduCam OV9281 USB, am-5749

Use AndyMark's specs for the complete camera. The OMNIVISION specs describe the sensor behind its lens and USB board. [AndyMark am-5749](https://andymark.com/products/arducam-camera) · [OMNIVISION OV9281 product brief](https://www.ovt.com/wp-content/uploads/2024/05/OV9281-PB-v1.4-WEB.pdf#page=2)

| Property | Published value |
| --- | --- |
| Sensor | OMNIVISION OV9281, 1/4-inch optical format, monochrome, global shutter |
| Sensor geometry | 3.0 µm square pixels. OMNIVISION lists a 1296 × 816 active array and an image area of 3.896 × 2.453 mm. |
| Module output | 1280 × 800 at 100 fps over USB. The bare sensor supports up to 120 fps at that raster and 8-bit or 10-bit RAW. AndyMark gives no USB encoding or bit depth. |
| Lens | M12 mount, manually adjusted focus, published minimum focus distance of 1 m |
| Field of view | 70° horizontal. Vertical and diagonal values are absent from the module listing. |
| Spectral response | The bare sensor has near-infrared sensitivity. The IR filter on the AndyMark module is unspecified. |
| Chief ray angle | OMNIVISION lists 9° for the sensor. This is an angle for coupling light into the sensor pixels. Use the lens's 70° horizontal field for projection. |

The exact lens model, effective focal length, aperture, and distortion coefficients are unpublished for am-5749 in the sources above. The 70° field and 3.0 µm pitch imply about **2.74 mm** effective focal length under a rectilinear model with a one-to-one 1280-pixel sensor crop. Treat this as an estimate. AndyMark's listing does not establish which Arducam factory SKU or lens revision it ships.

## Raspberry Pi Camera Module 3

The product link covers four variants. All use the Sony IMX708 stacked, back-illuminated color Quad Bayer sensor with 4608 × 2592 active pixels, 1.4 µm square pitch, and a 7.4 mm sensor diagonal. The sensor sends RAW10 over CSI-2. The final operator image depends on the ISP and encoder configuration. Raspberry Pi publishes a transmission graph in its hardware documentation. [Product brief, pp. 2–5](https://pip-assets.raspberrypi.com/categories/786-raspberry-pi-camera-module-3/documents/RP-008151-DS-1-camera-module-3-product-brief.pdf?disposition=inline) · [Camera Module 3 documentation](https://www.raspberrypi.com/documentation/accessories/camera-module-3.html#transmission-characteristics)

| Variant | H / V / diagonal field of view | Focal length | Aperture | Focus range | IR filter |
| --- | --- | --- | --- | --- | --- |
| Standard | 66° / 41° / 75° | 4.74 mm | f/1.8 | 10 cm to infinity | Integrated |
| NoIR | 66° / 41° / 75° | 4.74 mm | f/1.8 | 10 cm to infinity | No IR-cut filter |
| Wide | 102° / 67° / 120° | 2.75 mm | f/2.2 | 5 cm to infinity | Integrated |
| Wide NoIR | 102° / 67° / 120° | 2.75 mm | f/2.2 | 5 cm to infinity | No IR-cut filter |

The autofocus voice coil supports phase detection in visible light and contrast detection with visible or IR light. Raspberry Pi lists exposure up to 112 s in its hardware table and HDR output up to about 3 MP. The product brief lists 1080p50, 720p100, and 480p120 as common video outputs. The hardware docs also list 2304 × 1296 at 56 fps, 2304 × 1296 at 30 fps in HDR, and 1536 × 864 at 120 fps. The driver uses the full active field in the 2304 × 1296 sensor mode. The 1536 × 864 mode takes a central 3072 × 1728 crop before binning, so it narrows the view. Measure or log the sensor crop chosen for the operator stream. [Hardware specifications](https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications) · [Raspberry Pi IMX708 driver mode definitions](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/drivers/media/i2c/imx708.c)

The IMX708 uses a rolling shutter. Raspberry Pi also publishes separate ISP tuning files for the Standard and Wide lenses. Use the tuning file that matches the actual driver and ISP when comparing color, exposure, and lens shading. [Raspberry Pi engineer's shutter explanation](https://forums.raspberrypi.com/viewtopic.php?p=2302465) · [Standard tuning](https://github.com/raspberrypi/libcamera/blob/main/src/ipa/rpi/vc4/data/imx708.json) · [Wide tuning](https://github.com/raspberrypi/libcamera/blob/main/src/ipa/rpi/vc4/data/imx708_wide.json)

## Nominal Gazebo projection values

The table uses `fx = W / (2 tan(HFOV / 2))` and `fy = H / (2 tan(VFOV / 2))`. For the AndyMark camera, assume square pixels and set `fy = fx` to estimate a 47.27° vertical and 79.09° diagonal field. Use `cx = W/2`, `cy = H/2`, and zero skew as initial values. The listed fields may be rounded or measured with lens distortion. Keep the estimated pixel focal lengths separate from published millimetre focal lengths.

| Camera | Reference raster | Horizontal field, radians | `fx` px | `fy` px | `cx` px | `cy` px |
| --- | --- | --- | --- | --- | --- | --- |
| B0292 | 3264 × 2448 | 1.047198 | 2826.71 | 2815.01 | 1632 | 1224 |
| AndyMark am-5749 | 1280 × 800 | 1.221730 | 914.01 | 914.01 | 640 | 400 |
| Pi Module 3 Standard or NoIR | 4608 × 2592 | 1.151917 | 3547.85 | 3466.31 | 2304 | 1296 |
| Pi Module 3 Wide or Wide NoIR | 4608 × 2592 | 1.780236 | 1865.74 | 1958.04 | 2304 | 1296 |

The last row approximates the Wide camera's horizontal and vertical coverage with a rectilinear projection. It predicts about 109° diagonal, versus the published 120°. Use it for initial framing and verify the edge mapping with a calibrated lens model. SDFormat recommends a horizontal field of at most 90° for its perspective lens mapping. [SDFormat camera projection reference](https://sdformat.org/spec/1.10/sensor/)

For a known crop starting at `(x0, y0)`, subtract `x0` and `y0` from the principal point before resizing. Multiply `fx` and `cx` by the horizontal resize factor, and `fy` and `cy` by the vertical factor. Keep a separate profile for each actual video mode. [Gazebo camera setup guide](gazebo-cameras.md)

## Measurements still needed

Record each camera's model revision, lens, focus setting, mount pose, actual sensor crop, image size, and frame rate. Measure the assembled camera's intrinsics, distortion model and coefficients, and edge behavior with a checkerboard. The public module specs also leave gaps in lens shading, sharpness across the frame, exact spectral throughput, shutter readout timing, exposure response, and glass-to-display latency. Use sample footage or bench measurements before matching those effects in the operator view.
