/**
* This file is part of R-VIO2.
*
* Copyright (C) 2022 Zheng Huai <zhuai@udel.edu> and Guoquan Huang <ghuang@udel.edu>
* For more information see <http://github.com/rpng/R-VIO2>
*
* R-VIO2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* R-VIO2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with R-VIO2. If not, see <http://www.gnu.org/licenses/>.
*/

// Calibration-prior arithmetic used by Updater. The per-update measurement
// rows bound a single step; they are re-centred on the current estimate after
// every solve, so they cannot stop a weakly observable state from drifting
// over a long run. A frozen calibration instead needs a residual measured
// against the original seed at every update.
//
// Dependency-free so the prior can be tested without OpenCV or Eigen.

#ifndef RVIO2_CALIB_PRIOR_H
#define RVIO2_CALIB_PRIOR_H

#include <cmath>

namespace rvio2 {

// Hamilton product of two (x, y, z, w) quaternions.
inline void quat_multiply(const double a[4], const double b[4], double out[4]) {
    out[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    out[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    out[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    out[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

inline void quat_inverse(const double q[4], double out[4]) {
    out[0] = -q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = q[3];
}

// Rotation vector that rotates `current` back onto `seed`, expressed in the
// same left-perturbation convention as the filter update. A zero vector means
// the state is still at the seed.
inline void calibration_rotation_residual(const double seed[4],
                                          const double current[4],
                                          double out[3]) {
    double inverse[4];
    double delta[4];
    quat_inverse(current, inverse);
    quat_multiply(seed, inverse, delta);

    // Keep the shortest arc: q and -q describe the same rotation.
    if (delta[3] < 0.0) {
        for (int i = 0; i < 4; ++i) delta[i] = -delta[i];
    }

    const double s = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] +
                               delta[2] * delta[2]);
    if (s < 1e-12) {
        out[0] = out[1] = out[2] = 0.0;
        return;
    }

    const double angle = 2.0 * std::atan2(s, delta[3]);
    out[0] = angle * delta[0] / s;
    out[1] = angle * delta[1] / s;
    out[2] = angle * delta[2] / s;
}

// Weighted residual block for a seed-centred q/t/td prior. Returns false when
// the prior is disabled, in which case the caller adds nothing. The output is
// a 7-vector: rotation (3), translation (3), time offset (1).
inline bool calibration_prior_residual(const double seed_q[4],
                                       const double seed_t[3],
                                       double seed_td,
                                       const double current_q[4],
                                       const double current_t[3],
                                       double current_td,
                                       const double sigma_rot,
                                       const double sigma_trans,
                                       const double sigma_time,
                                       double residual[7]) {
    if (!(sigma_rot > 0.0) || !(sigma_trans > 0.0) || !(sigma_time > 0.0))
        return false;

    double rotation[3];
    calibration_rotation_residual(seed_q, current_q, rotation);

    const double w_rot = 1.0 / sigma_rot;
    const double w_trans = 1.0 / sigma_trans;
    const double w_time = 1.0 / sigma_time;

    for (int i = 0; i < 3; ++i) {
        residual[i] = w_rot * rotation[i];
        residual[3 + i] = w_trans * (seed_t[i] - current_t[i]);
    }
    residual[6] = w_time * (seed_td - current_td);
    return true;
}

}  // namespace rvio2

#endif
