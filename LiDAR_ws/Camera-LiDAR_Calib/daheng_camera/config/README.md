# Camera intrinsics

Converted from `AVP_calib/camN_calib/results/calibration.json` (OpenCV format)
into ROS `camera_info` YAML. All four are the same model, MER2-240-159U3C at
2048x1200, calibrated against a 9x8 inner-corner checkerboard with 123 mm squares.

| file | fx | fy | cx | cy | RMS reproj. | serial |
|------|-----|-----|-----|-----|------|--------|
| cam1.yaml | 2075.5 | 2074.5 | 1033.6 | 596.4 | 0.349 px | unknown |
| cam2.yaml | 2052.4 | 2052.4 | 1018.9 | 589.0 | 0.252 px | **FHH26070139** |
| cam3.yaml | 2056.0 | 2055.9 | 1031.2 | 583.1 | 0.278 px | unknown |
| cam4.yaml | 2069.6 | 2068.7 | 1026.1 | 587.7 | 0.221 px | unknown |

The source calibration files record no serial number, so the camera-to-file
mapping cannot be recovered from them. `cam2` was identified by the operator as
the camera with serial `FHH26070139`; the other three are unresolved. Confirm the
serial before reusing any of these — the four differ by about 1% in focal length,
which propagates straight into the extrinsic translation.

`rectification_matrix` is identity and `projection_matrix` is `[K|0]`: the driver
publishes raw sensor frames, so the images are still distorted and the rectified
frame coincides with the camera frame. This matches `image_state: DISTORTED`,
which is what `multisensor_calibration` defaults to.
