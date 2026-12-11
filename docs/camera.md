# Camera (Helios2+) in the app

Details of the camera side of the app: the live view, what a manual capture saves, and how
to use the camera code from Python. Scans save their own files (see the README, "Scan output").

## Live view and Camera / Display pages

* **Intensity**: the reflected illumination, shown like a greyscale photo. Use
  it to aim the camera.
* **Depth**: distance along the optical axis, near = bright. Black pixels have
  no valid depth. Hover over either image to read that pixel's X, Y, Z.
* **3D view**: the same frame as a point cloud in the camera's frame.
* **Readout** (top left of the 3D view): frame rate, frame ID, share of valid
  pixels, and the median distance at the image centre. **Legend** (bottom left)
  opens the axis colours and mouse controls. Messages appear in the top bar.
* **Capture frame** saves the next frame, with a screenshot of the window, to its
  own folder in the output folder.
* **Camera** page: whichever tuning features the connected camera
  exposes, in three groups. Hover over a setting for what it does. Changing one
  briefly restarts the stream.
  * *Mode and exposure*: operating mode, HDR mode, exposure, gain. While HDR is
    on, the camera locks accumulation; the low-noise HDR modes run as slowly as
    0.88 fps.
  * *Noise filters*: accumulation, spatial filter, flying-pixel filter and
    confidence filter. Each threshold is greyed out while its filter is off.
  * *Distance limits (removes points)*: minimum and maximum radial distance,
    applied in the camera, so points outside them are not saved. Each is a
    slider that is sent to the camera when released.
* **Display** tab, which changes only what is drawn:
  * *Hide points (view only)* hides points nearer than *Min* or farther than
    *Max* along the optical axis, for example to drop the background while
    aiming. Captures still save every point.
  * *Colour scale* sets the depth range the colours span, fitted to the scene
    by default.
  * *3D view*: point density and size.

## What a manual capture contains

Each capture is a folder `capture_<time>/` in the output folder, holding:

| File | Contents |
|---|---|
| `capture_<time>.npz` | Raw `(480, 640, 4)` uint16 payload, per-axis scale and offset, validity mask. The record of truth. |
| `capture_<time>.json` | Camera identity, settings, frame ID, timestamps, software versions. (Scan views add the robot state; see the README.) |
| `capture_<time>.ply` | Valid points in **metres**, camera frame, with an `intensity` property. |
| `capture_<time>_screenshot.png` | Live preview only: the whole window (image views, 3D view and side panel) showing the captured frame. |
| `capture_<time>_arena.ply` | Optional: the same frame written by LUCID's own library, in **millimetres**, for cross-checking. |

## Using the camera from code

```python
from scanner.camera import HeliosCamera, CameraSettings, save_capture, load_capture

settings = CameraSettings(image_accumulation=4, spatial_filter=True,
                          flying_pixels_removal=True, flying_pixels_threshold_mm=20)
with HeliosCamera(settings=settings) as camera:
    camera.start(triggered=True)
    # ... move the robot, wait until it has settled ...
    frame = camera.trigger()                 # one frame per software trigger
    paths = save_capture(frame, "data", camera_info=camera.info,
                         settings=camera.read_settings())

frame = load_capture(paths.npz)              # works without a camera or the SDK
points = frame.points_m()                    # (N, 3) valid points, metres
```

`frame.xyz_m`, `frame.intensity` and `frame.valid` keep the camera's 480 x 640
pixel grid. `SimulatedCamera` has the same
interface as `HeliosCamera`.
