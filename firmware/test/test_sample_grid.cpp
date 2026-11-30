#include <cassert>
#include <cstdio>
#include <cstdlib>

#include "imu/sample_grid.h"

namespace {

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAILED: %s\n", what);
        std::exit(1);
    }
}

}  // namespace

int main() {
    using namespace imu;

    const auto nominal = choosePeriod(true, kNominalPeriodNs);
    check(nominal.period_ns == kNominalPeriodNs, "nominal clock period");
    check(nominal.source == PeriodSource::NominalClock, "nominal clock source");
    check(!nominal.suspect, "nominal clock not suspect");

    const auto near = choosePeriod(true, kNominalPeriodNs + 1000);
    check(near.period_ns == kNominalPeriodNs, "near-nominal keeps nominal");
    check(!near.suspect, "near-nominal is quiet");

    const auto wrong = choosePeriod(true, 600000);
    check(wrong.period_ns == 600000, "large deviation trusts the count");
    check(wrong.source == PeriodSource::Measured, "large deviation is measured");
    check(wrong.suspect, "large deviation warns");

    const auto missing = choosePeriod(true, 0);
    check(missing.period_ns == kNominalPeriodNs, "missing count keeps nominal");
    check(missing.suspect, "missing count warns");

    const auto free_running = choosePeriod(false, 520833);
    check(free_running.period_ns == 520833, "free-running uses the count");
    check(free_running.source == PeriodSource::Measured,
          "free-running source is measured");

    const auto bad_free = choosePeriod(false, 1);
    check(bad_free.period_ns == kNominalPeriodNs, "bad free count falls back");
    check(bad_free.source == PeriodSource::Fallback, "bad free count is fallback");

    const auto agree_nominal =
        choosePeriodConfirmed(true, kNominalPeriodNs + 200,
                              kNominalPeriodNs - 200);
    check(agree_nominal.period_ns == kNominalPeriodNs,
          "agreeing nominal windows keep nominal");
    check(!agree_nominal.suspect, "agreeing nominal windows are quiet");

    const auto agree_other = choosePeriodConfirmed(true, 600000, 601000);
    check(agree_other.period_ns == 601000, "agreeing windows use the later count");
    check(agree_other.source == PeriodSource::Measured,
          "agreeing non-nominal windows are measured");
    check(agree_other.suspect, "agreeing non-nominal windows warn");

    const auto disagree = choosePeriodConfirmed(true, 600000, 620000);
    check(disagree.period_ns == kNominalPeriodNs,
          "disagreeing windows keep nominal");
    check(disagree.suspect, "disagreeing windows warn");

    const auto one_bad = choosePeriodConfirmed(true, 0, 0);
    check(one_bad.period_ns == kNominalPeriodNs, "failed windows keep nominal");
    check(one_bad.suspect, "failed windows warn");

    SampleGrid grid;
    check(grid.setPeriod(kNominalPeriodNs), "set nominal period");
    check(!grid.setPeriod(1), "reject implausible period");
    grid.reset(1000);
    check(grid.stamp() == 1000, "first stamp is the anchor");
    check(grid.stamp() == 1000 + kNominalPeriodNs, "second stamp advances");
    const int64_t forward = grid.reanchor(3000000, 2);
    check(forward > 0, "backlog re-anchor can move forward");
    const uint32_t clamps_before = grid.clampCount();
    const int64_t next_now = grid.nextNs();
    const int64_t backward = grid.reanchor(next_now - 1000000, 0);
    check(backward <= 0, "backward re-anchor cannot advance the grid");
    check(grid.nextNs() >= grid.lastStampNs() + grid.periodNs(),
          "clamped grid stays after the last emitted stamp");
    check(grid.clampCount() == clamps_before + 1, "clamp is counted");
    check(grid.stamp() > grid.lastStampNs() - 1, "stamps stay monotonic");

    check(SampleGrid::periodFromCounts(400000000, 640) == 625000,
          "period from counts");
    check(SampleGrid::periodFromCounts(0, 10) == 0, "zero wall time");
    check(SampleGrid::periodFromCounts(100, 0) == 0, "zero samples");

    std::printf("sample_grid: ok\n");
    return 0;
}
