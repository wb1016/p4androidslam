package space.cobaltworks.p4slam.time

import android.os.SystemClock

/**
 * The single time base used for every timestamp written to disk.
 *
 * Wall-clock reads can jump when the network corrects the device clock. Sensor
 * and camera events are stamped with [SystemClock.elapsedRealtimeNanos], which
 * never jumps, so the session pins one (monotonic, UTC) pair and converts
 * everything through it. A mid-session wall-clock step therefore cannot smear
 * across the log.
 */
object SessionClock {

    @Volatile
    var ntpOffsetMs: Long = 0L

    @Volatile
    var ntpRttMs: Long = -1L

    @Volatile
    var ntpOk: Boolean = false

    @Volatile
    private var monoBaseNs: Long = 0L

    @Volatile
    private var utcBaseNs: Long = 0L

    init {
        pin()
    }

    /** Re-pins the UTC-to-monotonic mapping after an NTP query or a new session. */
    fun pin() {
        monoBaseNs = SystemClock.elapsedRealtimeNanos()
        utcBaseNs = System.currentTimeMillis() * 1_000_000L + ntpOffsetMs * 1_000_000L
    }

    fun utcNowNs(): Long = utcFromMonoNs(SystemClock.elapsedRealtimeNanos())

    fun utcFromMonoNs(monoNs: Long): Long = utcBaseNs + (monoNs - monoBaseNs)

    fun monoFromUtcNs(utcNs: Long): Long = monoBaseNs + (utcNs - utcBaseNs)

    fun nextBoundaryAfterNs(ns: Long): Long = ClockMath.nextBoundaryAfter(ns)
}
