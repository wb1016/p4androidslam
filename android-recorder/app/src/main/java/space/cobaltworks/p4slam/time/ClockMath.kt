package space.cobaltworks.p4slam.time

/**
 * Pure clock arithmetic shared by the recorder and its unit tests.
 *
 * Both recorders place the session start on a shared UTC grid: the first
 * half-second boundary at or after (request onset + guard). An instant that
 * already lies exactly on the grid maps to itself, which is what the P4
 * firmware does. Keeping the rule here makes it testable without Android.
 */
object ClockMath {

    const val BOUNDARY_NS: Long = 500_000_000L

    /** Smallest multiple of [BOUNDARY_NS] that is greater than or equal to [ns]. */
    fun nextBoundaryAfter(ns: Long): Long =
        Math.floorDiv(ns + BOUNDARY_NS - 1, BOUNDARY_NS) * BOUNDARY_NS

    /**
     * SNTP clock offset in milliseconds from the four packet timestamps.
     *
     * The server clock is offset from the device clock by
     * `((t2 - t1) + (t3 - t4)) / 2`; path asymmetry cancels to first order.
     */
    fun sntpOffsetMs(t1: Long, t2: Long, t3: Long, t4: Long): Long =
        ((t2 - t1) + (t3 - t4)) / 2
}
