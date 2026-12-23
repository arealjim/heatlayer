# camera.json — the thermal camera's model

heatlayer draws the heat picture as seen by a real camera: for each eye, each surface SteamVR knows about (the
depth mesh the passthrough is projected onto) is looked up in the thermal camera through this model, so warm things
land where you see them, near and far. The model is the camera's lens and where it sits on the headset.

heatlayer ships one, `share/camera-default.json`, fitted for an InfiRay P2 Pro mounted at the **front centre of
the visor, angled about 16° down**. If your camera sits elsewhere, put your own at
`~/.config/heatlayer/camera.json`: when that file exists it is always used instead of the default (if it is
unusable, `heatlayer status` says why under `camera`, and the view falls back to a flat panel). Remove it to go
back to the default. The file is read when the view starts and again whenever it changes.

## The format

    {
      "version": 1,
      "model": "kb4",                 # Kannala-Brandt (OpenCV fisheye) — or "pinhole" (k all zero)
      "w": 256, "h": 192,             # the DISPLAYED thermal picture (after view.json "flip"), pixel centres at
                                      #   integer coords: u = 0..w-1 left->right, v = 0..h-1 top->bottom
      "fx": ..., "fy": ..., "cx": ..., "cy": ...,
      "k": [k1, k2, k3, k4],          # KB4: theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8);
                                      #   u = fx * theta_d * x / r + cx, v = fy * theta_d * y / r + cy
      "head_from_cam": [12 floats],   # 3x4 row-major [R | t]: camera axes OpenCV (x right, y down, z out of the
                                      #   lens) -> head axes OpenVR (x right, y up, -z ahead), metres
      "rms_deg": ..., "fitted_at": "...", "from": ["..."], "notes": "..."
    }

Required: `w`, `h`, `fx`, `fy`, `cx`, `cy`, `head_from_cam` (12 numbers); `model` is `kb4` (the default) or
`pinhole`. `rms_deg`, `fitted_at`, `from` and `notes` are for people (status shows the first two); other keys are
ignored.

A point p in the head frame is in the camera at c = R^T (p - t). The head frame is OpenVR's: its origin is the point
between your eyes, x to the right, y up, and you look along -z. These are the same conventions OpenCV uses for
camera calibration, so a calibration from OpenCV (`cv2.fisheye` for kb4, or a pinhole with no distortion) can be
written straight into this file once its extrinsics are expressed in the head frame.

## Rendering

For each eye, for each vertex of the depth mesh that falls inside the picture's footprint: world point -> head frame
at the moment the thermal frame was taken -> thermal camera (this file) -> distorted pixel -> sample. Surfaces with
no mesh (beyond it, holes) fall back to a far plane 5 m out.
