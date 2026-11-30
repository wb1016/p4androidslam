// Guards applied to one visual update before it is written into the filter
// state. Dependency-free so the arithmetic can be unit-tested directly.

#ifndef RVIO2_UPDATE_GUARD_H
#define RVIO2_UPDATE_GUARD_H

#include <cmath>

namespace rvio2 {

inline constexpr float kRadiansToDegrees = 57.2957795130823208768f;

// Limit a rotation-vector correction to max_rad without changing its
// direction. Returns true when the vector was shortened; the optional output
// is the original angle in degrees. A non-positive limit disables the guard.
inline bool clamp_rotation_step(float r[3], float max_rad,
                                float* original_deg = nullptr) {
    if (!(max_rad > 0.0f))
        return false;

    const float norm = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    if (!(norm > max_rad))
        return false;

    const float scale = max_rad / norm;
    r[0] *= scale;
    r[1] *= scale;
    r[2] *= scale;

    if (original_deg)
        *original_deg = norm * kRadiansToDegrees;
    return true;
}

// True only when every entry of the solved correction is finite. A degenerate
// normal-equation system can produce NaN or Inf with residual checks still
// looking healthy; applying such a step poisons the whole state.
inline bool finite_correction(const float* values, int count) {
    for (int i = 0; i < count; ++i) {
        if (!std::isfinite(values[i]))
            return false;
    }
    return true;
}

}  // namespace rvio2

#endif
