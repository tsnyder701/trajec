# Change Log

All notable changes to this project will be documented in this file.
This change log follows the conventions of [keepachangelog.com](http://keepachangelog.com/).

## [Unreleased]

## 0.1.0 - 2026-04-08
### Added
- Initial release.
- HSV-based ball detection with CLAHE V-channel normalisation, morphological
  open/close, ellipse fitting, eccentricity and solidity filters.
- Kalman filter tracking (x, y, vx, vy state; gravity control input) with
  two-stage tentative→active promotion.
- Kinematic gap-filling: missed frames are filled with parabola-predicted
  positions under -32 ft/s² gravity and stored as interpolated detections.
- Automatic frame registration via Shi-Tomasi corner detection, LK optical flow
  (reference→current, no drift), RANSAC homography, and grid-based inlier
  selection for spatial coverage.
- Interactive Swing setup UI: reference frame & origin selection, registration
  tracking verification scrubber, HSV threshold tuning with live mask preview,
  auto and manual scale calibration, exclusion zone and tracking zone editors.
- CSV and JFreeChart plot output (per-ball trajectory + summary overlay).
- Annotated output video with detection ellipses and track overlays.
- `scripts/install-opencv.sh` to build OpenCV 4.13.0 with Java bindings from
  source (Homebrew formula omits JNI).
