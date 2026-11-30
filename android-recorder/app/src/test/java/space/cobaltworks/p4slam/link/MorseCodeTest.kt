package space.cobaltworks.p4slam.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Test

class MorseCodeTest {

    @Test
    fun commandDurationsFollowTheTwoOfTwoContract() {
        assertEquals(1_220, MorseCode.messageDurationMs(MorseCode.Command.START_1))
        assertEquals(1_220, MorseCode.messageDurationMs(MorseCode.Command.START_2))
        assertEquals(1_220, MorseCode.messageDurationMs(MorseCode.Command.START_3))
        assertEquals(660, MorseCode.messageDurationMs(MorseCode.Command.END_1))
        assertEquals(940, MorseCode.messageDurationMs(MorseCode.Command.END_2))
        assertEquals(1_220, MorseCode.messageDurationMs(MorseCode.Command.END_3))

        for (command in MorseCode.Command.entries) {
            val expectedSamples =
                MorseCode.messageDurationMs(command) * MorseCode.SAMPLE_RATE / 1_000
            assertEquals(command.name, expectedSamples, MorseCode.waveform(command).size)
        }
    }

    @Test
    fun eachAttemptHasItsOwnSyllable() {
        assertEquals(listOf(true, true, true), MorseCode.Command.START_1.symbols)
        assertEquals(listOf(true, true, false), MorseCode.Command.START_2.symbols)
        assertEquals(listOf(false, false, false), MorseCode.Command.START_3.symbols)
        assertEquals(listOf(true), MorseCode.Command.END_1.symbols)
        assertEquals(listOf(false, true), MorseCode.Command.END_2.symbols)
        assertEquals(listOf(false, false, true), MorseCode.Command.END_3.symbols)

        for (command in MorseCode.Command.entries) {
            assertEquals(command, MorseCode.decode(command.symbols))
        }
        assertNull(MorseCode.decode(listOf(false)))
        assertNull(MorseCode.decode(listOf(true, false)))
        assertNull(MorseCode.decode(listOf(true, true)))
        assertNull(MorseCode.decode(emptyList()))
    }

    @Test
    fun attemptSelectionClampsAndKeepsKind() {
        assertEquals(MorseCode.Command.START_1, MorseCode.Command.forAttempt(MorseCode.Kind.START, 0))
        assertEquals(MorseCode.Command.START_2, MorseCode.Command.forAttempt(MorseCode.Kind.START, 2))
        assertEquals(MorseCode.Command.START_3, MorseCode.Command.forAttempt(MorseCode.Kind.START, 9))
        assertEquals(MorseCode.Command.END_1, MorseCode.Command.forAttempt(MorseCode.Kind.END, -3))
        assertEquals(MorseCode.Command.END_3, MorseCode.Command.forAttempt(MorseCode.Kind.END, 3))
        for (command in MorseCode.Command.entries) {
            assertEquals(command, MorseCode.Command.forAttempt(command.kind, command.attempt))
        }
    }

    @Test
    fun waveformsAreCachedPerCommand() {
        val first = MorseCode.waveform(MorseCode.Command.START_1)
        val second = MorseCode.waveform(MorseCode.Command.START_1)
        assertSame(first, second)
        assertNotSame(first, MorseCode.waveform(MorseCode.Command.START_2))
        assertNotSame(first, MorseCode.waveform(MorseCode.Command.END_1))
    }

    @Test
    fun linkTimingConstantsStayPinned() {
        assertEquals(500_000_000L, MorseCode.TURNAROUND_QUIET_NS)
        assertEquals(1_000_000_000L, MorseCode.TURNAROUND_MAX_WAIT_NS)
        assertEquals(300_000_000L, MorseCode.REVERB_MUTE_NS)
        assertEquals(60, MorseCode.REPEAT_EARLY_BLOCKS)
        assertEquals(110, MorseCode.REPEAT_LATE_BLOCKS)
        assertEquals(24, MorseCode.LETTER_CLOSE_BLOCKS)
        assertEquals(16, MorseCode.ELEMENT_BLOCKS)
    }
}
