package space.cobaltworks.p4slam.session

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import space.cobaltworks.p4slam.link.MorseCode

class AckIdentityTest {

    private val startMessageNs =
        MorseCode.messageDurationMs(MorseCode.Command.START_1) * 1_000_000L
    private val firstOnset = 10_000_000_000L
    private val secondOnset = firstOnset + 3_820_000_000L

    @Test
    fun echoNamesTheAttemptThatWasAnchored() {
        val echoOfFirst = firstOnset + startMessageNs + 620_000_000L
        assertEquals(
            1,
            AckIdentity.validate(
                listOf(firstOnset),
                MorseCode.Kind.START,
                echoOfFirst,
                1,
            ),
        )
        assertEquals(
            1,
            AckIdentity.validate(
                listOf(firstOnset, secondOnset),
                MorseCode.Kind.START,
                echoOfFirst + 4_000_000_000L,
                1,
            ),
        )
        val echoOfSecond = secondOnset + startMessageNs + 620_000_000L
        assertEquals(
            2,
            AckIdentity.validate(
                listOf(firstOnset, secondOnset),
                MorseCode.Kind.START,
                echoOfSecond,
                2,
            ),
        )
    }

    @Test
    fun echoForAnUnsentAttemptIsRejected() {
        val echo = firstOnset + startMessageNs + 620_000_000L
        assertNull(AckIdentity.validate(listOf(firstOnset), MorseCode.Kind.START, echo, 2))
        assertNull(AckIdentity.validate(listOf(firstOnset), MorseCode.Kind.START, echo, 0))
        assertNull(AckIdentity.validate(listOf(firstOnset), MorseCode.Kind.START, echo, 4))
        assertNull(AckIdentity.validate(emptyList(), MorseCode.Kind.START, echo, 1))
    }

    @Test
    fun echoThatPredatesItsOwnMessageIsRejected() {
        val tooEarly = secondOnset - 1_000_000_000L
        assertNull(
            AckIdentity.validate(
                listOf(firstOnset, secondOnset),
                MorseCode.Kind.START,
                tooEarly,
                2,
            )
        )
        assertEquals(
            2,
            AckIdentity.validate(
                listOf(firstOnset, secondOnset),
                MorseCode.Kind.START,
                secondOnset + startMessageNs,
                2,
            ),
        )
    }

    @Test
    fun stopUsesTheShorterEndMessageLength() {
        val endMessageNs = MorseCode.messageDurationMs(MorseCode.Command.END_1) * 1_000_000L
        assertEquals(
            1,
            AckIdentity.validate(
                listOf(firstOnset),
                MorseCode.Kind.END,
                firstOnset + endMessageNs + 500_000_000L,
                1,
            ),
        )
        assertNull(
            AckIdentity.validate(
                listOf(firstOnset),
                MorseCode.Kind.END,
                firstOnset + endMessageNs - 1L,
                1,
            )
        )
    }
}
