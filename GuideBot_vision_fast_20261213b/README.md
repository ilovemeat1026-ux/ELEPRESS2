# Robot high-frame-rate vision, 2026-12-13

Robot: Intel RealSense D435i, serial 034422074673, connected at USB 2.1 (480 Mbps).
Original 640x480 raw capture measured 29.49 FPS; SDK depth alignment took 103.73 ms/frame and reduced throughput to 9.50 FPS.
424x240 RGB + 480x270 depth supports 60 FPS on the current USB connection. Raw capture measured 59.52 FPS, but SDK alignment still took 40.85 ms/frame (24.30 FPS).

Implemented a native alignment path with precomputed depth rays and extrinsic rotation. It uses the SDK corner-projection and nearest-depth collision rules, and rejects nonzero RGB distortion. Comparing 120 original-resolution frames against SDK alignment found 817 different pixels out of 36,864,000 (0.00222%). It is not bit-identical; projection floating-point rounding can affect boundaries.

The fast mode captures real 60 FPS low-resolution RGB and depth, aligns depth directly into the original 640x480 calibrated virtual camera, and remaps RGB using the measured intrinsics. The output is resampled; it does not contain native 640x480 image detail. Original reference files and motion controllers are preserved. No robot motion was started.

The vision service has a wall perception worker synchronized to new camera frames. HTTP consumers read its cached completed measurements; they do not run detection or busy-spin on newer camera sequences. Hand tracking remains available on demand through the existing endpoints. Round-button detection runs at half output resolution, with observations converted back to calibrated full-resolution coordinates.

Deployment: /home/lxy/GuideBot_vision_fast_20261212
Start after a reboot: python3 /home/lxy/GuideBot_vision_fast_20261212/start.py
The startup helper refuses to launch a second camera service. This is not configured as an automatic boot service.

Remote verification.json records a 20-second wall MJPEG stream test with simultaneous status polling. Video FPS counts actual MJPEG frames, not the configured camera rate.
Final verification: 666 MJPEG frames in 20.0177 seconds = 33.2706 FPS; 80 simultaneous status samples reported capture 33.1–33.3 FPS, wall perception 32.8–33.6 FPS, maximum frame age 40 ms, and no errors. This is a robot-local HTTP measurement; browser/network latency and physical stopping behavior remain unverified.
Re-test target recognition and pressing geometry in the actual scene before drawing conclusions about motion overshoot; no physical motion/press validation was performed.
