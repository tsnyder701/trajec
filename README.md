# trajec

Ball trajectory analysis tool for launched-ball video footage.

Processes high-frame-rate MP4 video to detect, track, and plot the parabolic
trajectory of a ball in flight. Uses OpenCV for frame registration, HSV-based
detection, and ellipse fitting; uses a Kalman filter with a gravity control
input to maintain tracks across missed frames.

## Prerequisites

- Java 11+
- [Leiningen](https://leiningen.org/)
- Homebrew (macOS)

OpenCV must be built from source with Java bindings (the Homebrew formula omits
them). Run once before first use:

```bash
scripts/install-opencv.sh
```

This downloads, builds, and installs OpenCV 4.13.0 (~15–30 min the first time).

## Usage

```
lein run -- --input VIDEO.mp4 --output results/
```

### Options

```
  -i, --input FILE        Input MP4 video file (required)
  -o, --output DIR        Output directory (default: results)
  -f, --actual-fps N      Actual capture FPS (default: 120)
  -r, --frame-range S:E   Process only frames S through E (e.g. 100:500)
  -p, --poly-degree N     Polynomial fit degree for trajectory plot (default: 4)
  -s, --skip-setup        Load saved setup from output dir, skip interactive setup
  -v, --verbose           Print per-frame detection info
  -h, --help
```

### Interactive setup

On first run (without `--skip-setup`) the tool walks through five steps:

1. **Reference frame & origin** — navigate to a clean frame and click the
   ground point below the robot launch position.
2. **Registration scan** — auto-detects 50 Shi-Tomasi corner features in the
   reference frame and verifies LK optical flow tracking quality across the
   full video. Lets you scrub through frames to confirm registration is stable.
3. **HSV threshold tuning** — navigate to a frame with the ball in flight and
   adjust hue/saturation/value sliders until the ball is cleanly isolated.
4. **Scale calibration** — scans all frames for ball-shaped blobs and uses the
   median size to compute px/inch. A manual two-click fallback is available.
5. **Exclusion zone** — draw a rectangle around the shooter exit to suppress
   false detections while the ball is still inside the robot.
6. **Tracking zones** — optionally restrict detection to one or more rectangular
   regions of interest.

Setup is saved to `OUTPUT_DIR/trajec.edn` and reloaded with `--skip-setup`.

## Output

- `annotated.mp4` — original video with detection ellipses and track overlays
- `trajectories.csv` — per-detection records (frame, time, x, y, velocities)
- `ball_N.png` — position vs. time plot with polynomial fit for each trajectory
- `summary.png` — all trajectories overlaid

## Algorithm overview

1. **Registration** — each frame is warped to the reference via a homography
   estimated from LK-tracked Shi-Tomasi corners (reference→current, no drift).
   RANSAC rejects outliers; up to 16 spatially-distributed inliers are used for
   the final least-squares homography.
2. **Detection** — CLAHE equalisation on the V channel, HSV threshold mask,
   morphological open+close, contour finding, ellipse fitting. Blobs are
   accepted if minor axis, eccentricity, and solidity all fall within limits.
3. **Tracking** — Kalman filter (state: x, y, vx, vy; control: gravity).
   Tentative tracks are promoted after 2 consecutive hits. Missed frames are
   filled kinematically (parabola under gravity) until the track is found again
   or times out after 20 misses.

## License

Copyright © 2026 Tim Snyder

This program and the accompanying materials are made available under the
terms of the Eclipse Public License 2.0 which is available at
http://www.eclipse.org/legal/epl-2.0.
