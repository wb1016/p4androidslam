#pragma once

// Timestamp grid for the IMU stream. Pure C++ so it can be exercised on the
// host without ESP-IDF. The grid advances by one period per emitted sample and
// can be re-anchored after FIFO data loss without ever moving backwards over
// already-written timestamps.

#include <cstdint>

namespace imu {

constexpr int64_t kNominalPeriodNs = 625'000;       // 1600 Hz design rate
constexpr int64_t kMinPeriodNs = 100'000;           // 10 kHz hard sanity bound
constexpr int64_t kMaxPeriodNs = 5'000'000;         // 200 Hz hard sanity bound
constexpr int64_t kPlausibleMinPeriodNs = kNominalPeriodNs / 4;
constexpr int64_t kPlausibleMaxPeriodNs = kNominalPeriodNs * 4;
constexpr int64_t kClockTolerancePpm = 2000;
constexpr int64_t kWindowAgreementPpm = 2000;

inline bool plausiblePeriod(int64_t period_ns) {
    return period_ns >= kPlausibleMinPeriodNs && period_ns <= kPlausibleMaxPeriodNs;
}

inline bool withinPpm(int64_t reference_ns, int64_t value_ns, int64_t ppm) {
    if (reference_ns <= 0 || value_ns <= 0) return false;
    const int64_t delta = value_ns > reference_ns ? value_ns - reference_ns
                                                  : reference_ns - value_ns;
    return delta * 1'000'000LL <= ppm * reference_ns;
}

enum class PeriodSource {
    NominalClock,   // crystal-locked sensor; nominal period is exact by design
    Measured,       // free-running sensor; wall-clock count is authoritative
    Fallback,       // no usable measurement
};

struct PeriodDecision {
    int64_t period_ns = kNominalPeriodNs;
    PeriodSource source = PeriodSource::Fallback;
    bool suspect = false;
};

// One window: crystal-locked output keeps its nominal period unless the count
// is both plausible and far enough from nominal to prove a real problem.
inline PeriodDecision choosePeriod(bool clock_locked, int64_t measured_ns) {
    const bool ok = plausiblePeriod(measured_ns);
    if (!clock_locked) {
        return ok ? PeriodDecision{measured_ns, PeriodSource::Measured, false}
                  : PeriodDecision{kNominalPeriodNs, PeriodSource::Fallback, false};
    }
    if (!ok) return {kNominalPeriodNs, PeriodSource::NominalClock, true};
    if (!withinPpm(kNominalPeriodNs, measured_ns, kClockTolerancePpm)) {
        return {measured_ns, PeriodSource::Measured, true};
    }
    return {kNominalPeriodNs, PeriodSource::NominalClock, false};
}

// Two consecutive windows. For a crystal-locked sensor, only agreement between
// the two windows may overrule the nominal period; a single noisy or transient
// window must not. Free-running sensors always prefer the later good window.
inline PeriodDecision choosePeriodConfirmed(bool clock_locked,
                                            int64_t first_ns,
                                            int64_t second_ns) {
    const bool first_ok = plausiblePeriod(first_ns);
    const bool second_ok = plausiblePeriod(second_ns);
    if (!clock_locked) {
        if (second_ok) return {second_ns, PeriodSource::Measured, false};
        if (first_ok) return {first_ns, PeriodSource::Measured, false};
        return {kNominalPeriodNs, PeriodSource::Fallback, false};
    }
    const bool agree = first_ok && second_ok &&
                       withinPpm(first_ns, second_ns, kWindowAgreementPpm);
    if (agree && !withinPpm(kNominalPeriodNs, first_ns, kClockTolerancePpm)) {
        return {second_ns, PeriodSource::Measured, true};
    }
    if (agree) return {kNominalPeriodNs, PeriodSource::NominalClock, false};
    return {kNominalPeriodNs, PeriodSource::NominalClock, true};
}

// Exact strings written to p4/meta.json. The "unavailable (" prefix is part of
// the QA contract.
inline const char* periodSourceText(PeriodSource source) {
    switch (source) {
        case PeriodSource::NominalClock: return "nominal CLKIN period";
        case PeriodSource::Measured: return "wall-clock sample count";
        case PeriodSource::Fallback: return "unavailable (period measurement failed)";
    }
    return "unavailable (unknown period source)";
}

inline const char* rateSourceText(PeriodSource source, bool suspect) {
    switch (source) {
        case PeriodSource::NominalClock:
            return suspect ? "nominal CLKIN period (measurement unconfirmed)"
                           : "nominal CLKIN period";
        case PeriodSource::Measured:
            return suspect ? "wall-clock sample count (CLKIN cross-check disagreed)"
                           : "wall-clock sample count";
        case PeriodSource::Fallback:
            return periodSourceText(source);
    }
    return periodSourceText(source);
}

class SampleGrid {
public:
    bool setPeriod(int64_t period_ns) {
        if (period_ns < kMinPeriodNs || period_ns > kMaxPeriodNs) return false;
        period_ns_ = period_ns;
        return true;
    }

    int64_t periodNs() const { return period_ns_; }
    bool initialized() const { return initialized_; }

    void reset(int64_t now_ns) {
        next_ns_ = now_ns;
        last_ns_ = now_ns - period_ns_;
        stamped_ = 0;
        clamped_ = 0;
        have_stamp_ = false;
        initialized_ = true;
    }

    int64_t stamp() {
        const int64_t t = next_ns_;
        last_ns_ = t;
        next_ns_ = t + period_ns_;
        ++stamped_;
        have_stamp_ = true;
        return t;
    }

    // Place the next stamp at "now minus the samples already waiting in the
    // FIFO". A backward move over an emitted stamp is clamped and counted.
    int64_t reanchor(int64_t now_ns, int64_t backlog_samples) {
        int64_t wanted = now_ns - backlog_samples * period_ns_;
        if (have_stamp_ && wanted < last_ns_ + period_ns_) {
            wanted = last_ns_ + period_ns_;
            ++clamped_;
        }
        const int64_t step = wanted - next_ns_;
        next_ns_ = wanted;
        return step;
    }

    int64_t nextNs() const { return next_ns_; }
    int64_t lastStampNs() const { return last_ns_; }
    int64_t stampedCount() const { return stamped_; }
    uint32_t clampCount() const { return clamped_; }

    static int64_t periodFromCounts(int64_t wall_delta_ns, int64_t samples) {
        if (wall_delta_ns <= 0 || samples <= 0) return 0;
        return wall_delta_ns / samples;
    }

private:
    int64_t period_ns_ = kNominalPeriodNs;
    int64_t next_ns_ = 0;
    int64_t last_ns_ = 0;
    int64_t stamped_ = 0;
    uint32_t clamped_ = 0;
    bool have_stamp_ = false;
    bool initialized_ = false;
};

}  // namespace imu
