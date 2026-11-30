package space.cobaltworks.p4slam.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Runs the real waveform generator through the real decoder on a virtual
 * sample clock. The phone and P4 share these constants, so a successful
 * round-trip here protects the acoustic start and stop commands.
 */
class MorseRoundTripTest {

    private var clockNs = 0L

    private fun feed(decoder: MorseDecoder, chunk: ShortArray) {
        clockNs += MorseCode.samplesDurationNs(chunk.size.toLong())
        decoder.feed(chunk, chunk.size)
    }

    private fun stream(
        decoder: MorseDecoder,
        samples: ShortArray,
        chunkSize: Int,
        offset: Int = 0,
        length: Int = samples.size,
    ) {
        var cursor = offset
        val end = offset + length
        while (cursor < end) {
            val count = minOf(chunkSize, end - cursor)
            feed(decoder, samples.copyOfRange(cursor, cursor + count))
            cursor += count
        }
    }

    private fun silence(decoder: MorseDecoder, blocks: Int, chunkSize: Int = 240) {
        val samples = ShortArray(MorseCode.BLOCK_SAMPLES * blocks)
        stream(decoder, samples, chunkSize)
    }

    private fun roundTrip(
        command: MorseCode.Command,
        chunkSize: Int,
        rxLatencyNs: Long = 0L,
    ): MorseDecoder.Event {
        clockNs = T0_NS + rxLatencyNs
        val decoder = MorseDecoder({ clockNs }, rxLatencyNs)
        stream(decoder, MorseCode.waveform(command), chunkSize)
        silence(decoder, blocks = 300, chunkSize = chunkSize)

        val event = decoder.poll()
        assertNotNull("no event for $command at chunk $chunkSize", event)
        assertNull("more than one event for $command", decoder.poll())
        return event!!
    }

    @Test
    fun everyCommandRoundTripsAtSeveralChunkSizes() {
        for (command in MorseCode.Command.entries) {
            for (chunkSize in intArrayOf(240, 517, 1)) {
                val event = roundTrip(command, chunkSize)
                assertEquals("command mismatch at chunk $chunkSize", command, event.command)
                assertTrue(
                    "onset error ${event.onsetUtcNs - T0_NS} ns at chunk $chunkSize",
                    abs(event.onsetUtcNs - T0_NS) <= MorseCode.samplesDurationNs(1),
                )
            }
        }
    }

    @Test
    fun onsetIsBackDatedThroughCaptureLatency() {
        for (command in MorseCode.Command.entries) {
            val event = roundTrip(command, chunkSize = 517, rxLatencyNs = MorseCode.RX_LATENCY_NS)
            assertEquals(command, event.command)
            assertTrue(abs(event.onsetUtcNs - T0_NS) <= MorseCode.samplesDurationNs(1))
        }
    }

    @Test
    fun aLetterWithoutItsRepeatIsDiscarded() {
        clockNs = T0_NS
        val decoder = MorseDecoder({ clockNs })
        val oneLetterSamples = MorseCode.ELEMENT_MS * MorseCode.SAMPLE_RATE / 1_000
        stream(
            decoder,
            MorseCode.waveform(MorseCode.Command.END_1),
            chunkSize = 240,
            length = oneLetterSamples,
        )
        silence(decoder, blocks = 400)
        assertNull(decoder.poll())
        assertTrue(decoder.stats().abortUnconfirmed >= 1)
    }

    @Test
    fun replyAfterOwnTransmissionIsNotSwallowedByItsTail() {
        val reply = MorseCode.Command.START_2
        clockNs = 0L
        val decoder = MorseDecoder({ clockNs })
        val ownMessageNs = MorseCode.messageDurationMs(MorseCode.Command.START_1) * 1_000_000L

        decoder.muteUntil(ownMessageNs + MorseCode.REVERB_MUTE_NS)
        stream(decoder, MorseCode.waveform(MorseCode.Command.START_1), chunkSize = 240)
        decoder.resetMessageAfterMute()

        assertNull("our own transmission must not decode", decoder.poll())
        assertTrue("transmission blocks must be muted", decoder.stats().blocksMuted > 0)

        silence(decoder, blocks = 80)
        assertTrue("decoder must be idle after the mute", decoder.idle())

        val replyAtNs = ownMessageNs + MorseCode.TURNAROUND_QUIET_NS
        while (clockNs < replyAtNs) silence(decoder, blocks = 10)
        stream(decoder, MorseCode.waveform(reply), chunkSize = 240)
        silence(decoder, blocks = 100)

        val event = decoder.poll()
        assertNotNull("reply after the turn-around must decode", event)
        assertEquals(reply, event!!.command)
        assertTrue(
            "reply onset belongs to the reply, not our tail",
            event.onsetUtcNs >= replyAtNs - MorseCode.samplesDurationNs(
                MorseCode.BLOCK_SAMPLES.toLong()
            ),
        )
        assertNull(decoder.poll())
    }

    @Test
    fun anOutOfContractRepeatDoesNotConfirm() {
        clockNs = T0_NS
        val decoder = MorseDecoder({ clockNs })
        val full = MorseCode.waveform(MorseCode.Command.START_1)
        val letterSamples = 360 * MorseCode.SAMPLE_RATE / 1_000

        stream(decoder, full, chunkSize = 240, length = letterSamples)
        silence(decoder, blocks = 160)
        stream(decoder, full, chunkSize = 240, length = letterSamples)
        silence(decoder, blocks = 200)

        assertNull("a late repeat must not confirm", decoder.poll())
        assertTrue(decoder.stats().abortUnconfirmed >= 1)

        clockNs = T0_NS
        val inContract = MorseDecoder({ clockNs })
        stream(inContract, full, chunkSize = 240)
        silence(inContract, blocks = 100)
        val event = inContract.poll()
        assertNotNull("the 500 ms repeat still confirms", event)
        assertEquals(MorseCode.Command.START_1, event!!.command)
    }

    private companion object {
        const val T0_NS = 1_700_000_000_000_000_000L
    }
}
