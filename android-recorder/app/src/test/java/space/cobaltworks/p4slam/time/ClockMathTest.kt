package space.cobaltworks.p4slam.time

import org.junit.Assert.assertEquals
import org.junit.Test

class ClockMathTest {

    @Test
    fun boundaryUsesCeilingSemantics() {
        assertEquals(0L, ClockMath.nextBoundaryAfter(0L))
        assertEquals(500_000_000L, ClockMath.nextBoundaryAfter(1L))
        assertEquals(500_000_000L, ClockMath.nextBoundaryAfter(499_999_999L))
        assertEquals(500_000_000L, ClockMath.nextBoundaryAfter(500_000_000L))
        assertEquals(1_000_000_000L, ClockMath.nextBoundaryAfter(500_000_001L))
        assertEquals(1_500_000_000L, ClockMath.nextBoundaryAfter(1_000_000_001L))
    }

    @Test
    fun startRuleMatchesTheFirmwareComposition() {
        val onset = 1_234_567_890_000L
        val guard = 4_000_000_000L
        val grid = 500_000_000L
        val expected = ((onset + guard) + grid - 1) / grid * grid
        assertEquals(expected, ClockMath.nextBoundaryAfter(onset + guard))
    }

    @Test
    fun sntpOffsetComesFromAllFourTimestamps() {
        val t1 = 1_000L
        val t2 = 1_080L
        val t3 = 1_085L
        val t4 = 1_055L
        assertEquals(55L, ClockMath.sntpOffsetMs(t1, t2, t3, t4))
        assertEquals(0L, ClockMath.sntpOffsetMs(100L, 130L, 135L, 165L))
    }
}
