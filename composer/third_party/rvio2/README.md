# R-VIO2 upstream source

The files under `composer/src/rvio2/` are derived from R-VIO2:

- Upstream: https://github.com/rpng/R-VIO2
- Pinned commit: `55770fcaae2763fcba454289c7b966b32b126dd3`
- License: GPL-3.0-or-later (see `LICENSE` in this directory)

The upstream estimator files retain their copyright and license headers. The
plain C++ changes in this repository remove ROS dependencies, add a
`System` front-end that reads OpenCV settings and returns pose records, and
add the static-initialization, calibration-prior, and update-guard behavior
documented in the source comments.
