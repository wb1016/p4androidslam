package space.cobaltworks.p4slam.link

import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Decodes the fixed-element two-tone link described in [MorseCode].
 *
 * Rising edges alone delimit structure, so a decaying speaker tail cannot open
 * a new element. Each element is classified by the majority of its middle
 * window, and a letter is accepted only after its repeat copy agrees. Blocks
 * are timestamped at their first sample, back-dated from the capture clock;
 * this is the onset the session uses as an acoustic anchor.
 *
 * The record thread calls [feed] and [poll]. The sender only touches the mute
 * window and the reset flag, which are volatile.
 */
class MorseDecoder(
    private val clockUtcNs: () -> Long,
    private val rxLatencyNs: Long = MorseCode.RX_LATENCY_NS,
) {

    data class Event(val command: MorseCode.Command, val onsetUtcNs: Long)

    data class Stats(
        var blocks: Long = 0,
        var blocksMuted: Long = 0,
        var elements: Long = 0,
        var letters: Long = 0,
        var messages: Long = 0,
        var abortVotes: Long = 0,
        var abortNoise: Long = 0,
        var abortSymbols: Long = 0,
        var abortLetter: Long = 0,
        var abortUnconfirmed: Long = 0,
        var abortMismatch: Long = 0,
        var edges: Long = 0,
        var peakAmp: Float = 0f,
    )

    private enum class Tone { QUIET, UNCERTAIN, TONE_3K, TONE_6K, NOISE }

    private enum class Mark { DOT, DASH }

    private enum class Phase { IDLE, ELEMENT, LETTER_END, REPEAT }

    private val queue = ArrayDeque<Event>()
    private val block = ShortArray(MorseCode.BLOCK_SAMPLES)
    private var blockFill = 0
    private val marks = ArrayList<Mark>(MorseCode.MAX_ELEMENTS)

    private var phase = Phase.IDLE
    private var elementBlocks = 0
    private var votes3k = 0
    private var votes6k = 0
    private var noiseBlocks = 0
    private var gapBlocks = 0
    private var gapBlocksLeft = 0
    private var gapFloor = Float.MAX_VALUE

    private var haveFirst = false
    private var firstCommand = MorseCode.Command.START_1
    private var firstOnsetNs = 0L
    private var repeatBlocksLeft = 0

    @Volatile
    private var mutedUntilNs = 0L

    @Volatile
    private var resetWhenAudible = false

    @Volatile
    private var lastInboundToneNs = 0L

    private val counters = Stats()

    private val coeff3k =
        (2.0 * Math.cos(2.0 * Math.PI * MorseCode.BIN_3K / MorseCode.BLOCK_SAMPLES)).toFloat()
    private val coeff6k =
        (2.0 * Math.cos(2.0 * Math.PI * MorseCode.BIN_6K / MorseCode.BLOCK_SAMPLES)).toFloat()

    @Synchronized
    fun feed(samples: ShortArray, count: Int) {
        val firstSampleNs = clockUtcNs() - rxLatencyNs - MorseCode.samplesDurationNs(count.toLong())
        for (i in 0 until count) {
            block[blockFill++] = samples[i]
            if (blockFill == MorseCode.BLOCK_SAMPLES) {
                val blockOnset = firstSampleNs +
                    MorseCode.samplesDurationNs((i - (MorseCode.BLOCK_SAMPLES - 1)).toLong())
                consume(block, blockOnset)
                blockFill = 0
            }
        }
    }

    @Synchronized
    fun poll(): Event? = queue.removeFirstOrNull()

    /** Clears decoder state so no event from a previous session can leak in. */
    @Synchronized
    fun resetSession() {
        queue.clear()
        resetMessage()
        blockFill = 0
        counters.blocks = 0
        counters.blocksMuted = 0
        mutedUntilNs = 0L
        resetWhenAudible = false
        lastInboundToneNs = 0L
    }

    fun muteUntil(utcNs: Long) {
        if (utcNs > mutedUntilNs) mutedUntilNs = utcNs
    }

    fun resetMessageAfterMute() {
        resetWhenAudible = true
    }

    fun lastInboundToneNs(): Long = lastInboundToneNs

    fun idle(): Boolean = phase == Phase.IDLE

    @Synchronized
    fun stats(): Stats = counters.copy()

    private fun resetMessage() {
        phase = Phase.IDLE
        marks.clear()
        haveFirst = false
        firstOnsetNs = 0L
        repeatBlocksLeft = 0
        elementBlocks = 0
        votes3k = 0
        votes6k = 0
        noiseBlocks = 0
        gapBlocks = 0
        gapBlocksLeft = 0
        gapFloor = Float.MAX_VALUE
    }

    private fun goertzelAmp(samples: ShortArray, coefficient: Float): Float {
        val n = MorseCode.BLOCK_SAMPLES
        var s1 = 0f
        var s2 = 0f
        for (i in 0 until n) {
            val s0 = samples[i] + coefficient * s1 - s2
            s2 = s1
            s1 = s0
        }
        val power = s1 * s1 + s2 * s2 - coefficient * s1 * s2
        return if (power > 0f) 2f * sqrt(power) / n else 0f
    }

    private fun classify(samples: ShortArray): Pair<Tone, Float> {
        val amp3 = goertzelAmp(samples, coeff3k)
        val amp6 = goertzelAmp(samples, coeff6k)
        val strong = max(amp3, amp6)
        val weak = min(amp3, amp6)
        val tone = when {
            strong < MorseCode.TONE_LOW -> Tone.QUIET
            strong <= MorseCode.TONE_HIGH -> Tone.UNCERTAIN
            weak > 0f && 20f * log10(strong / weak) < MorseCode.TONE_RATIO_DB -> Tone.NOISE
            amp6 >= amp3 -> Tone.TONE_6K
            else -> Tone.TONE_3K
        }
        return tone to strong
    }

    private fun isRisingEdge(tone: Tone, amplitude: Float): Boolean {
        if (tone != Tone.TONE_3K && tone != Tone.TONE_6K) return false
        if (gapBlocks < MorseCode.MIN_GAP_BLOCKS) return false
        return amplitude > MorseCode.EDGE_GAIN * max(gapFloor, MorseCode.TONE_LOW)
    }

    private fun openElement(
        tone: Tone,
        onsetNs: Long,
        clearMarks: Boolean,
        newMessage: Boolean,
    ) {
        if (clearMarks) marks.clear()
        if (newMessage) firstOnsetNs = onsetNs
        votes3k = 0
        votes6k = 0
        noiseBlocks = 0
        elementBlocks = 0
        phase = Phase.ELEMENT
        if (tone == Tone.TONE_6K) votes6k++ else votes3k++
        counters.edges++
    }

    private fun closeElement() {
        if (marks.size >= MorseCode.MAX_ELEMENTS) {
            counters.abortSymbols++
            resetMessage()
            return
        }
        if (votes3k + votes6k < MorseCode.MIN_VOTES) {
            counters.abortVotes++
            resetMessage()
            return
        }
        if (noiseBlocks > MorseCode.MAX_NOISE_BLOCKS) {
            counters.abortNoise++
            resetMessage()
            return
        }
        marks.add(if (votes6k > votes3k) Mark.DOT else Mark.DASH)
        counters.elements++
        phase = Phase.LETTER_END
        gapBlocksLeft = MorseCode.LETTER_CLOSE_BLOCKS
        gapBlocks = 0
        gapFloor = Float.MAX_VALUE
    }

    private fun closeLetter() {
        counters.letters++
        val decoded = MorseCode.decode(marks.map { it == Mark.DOT })
        if (decoded == null) {
            counters.abortLetter++
            resetMessage()
            return
        }
        if (!haveFirst) {
            firstCommand = decoded
            haveFirst = true
            repeatBlocksLeft = MorseCode.REPEAT_LATE_BLOCKS
            phase = Phase.REPEAT
            gapBlocks = 0
            gapFloor = Float.MAX_VALUE
            return
        }
        if (decoded == firstCommand) {
            if (queue.size < EVENT_QUEUE_LIMIT) {
                queue.addLast(Event(decoded, firstOnsetNs))
                counters.messages++
            }
        } else {
            counters.abortMismatch++
        }
        resetMessage()
    }

    private fun consume(samples: ShortArray, onsetNs: Long) {
        if (onsetNs < mutedUntilNs) {
            counters.blocksMuted++
            return
        }
        if (resetWhenAudible) {
            resetWhenAudible = false
            resetMessage()
        }

        val (tone, amplitude) = classify(samples)
        counters.blocks++
        if (amplitude > counters.peakAmp) counters.peakAmp = amplitude
        if (tone == Tone.TONE_3K || tone == Tone.TONE_6K) lastInboundToneNs = onsetNs

        when (phase) {
            Phase.IDLE -> {
                if (tone == Tone.TONE_3K || tone == Tone.TONE_6K) {
                    openElement(tone, onsetNs, clearMarks = true, newMessage = true)
                }
            }

            Phase.ELEMENT -> {
                elementBlocks++
                if (elementBlocks in MorseCode.VOTE_FIRST_BLOCK..MorseCode.VOTE_LAST_BLOCK) {
                    when (tone) {
                        Tone.TONE_6K -> votes6k++
                        Tone.TONE_3K -> votes3k++
                        Tone.NOISE -> noiseBlocks++
                        else -> Unit
                    }
                }
                if (elementBlocks >= MorseCode.ELEMENT_BLOCKS) closeElement()
            }

            Phase.LETTER_END -> {
                gapBlocks++
                if (amplitude < gapFloor) gapFloor = amplitude
                if (isRisingEdge(tone, amplitude)) {
                    openElement(tone, onsetNs, clearMarks = false, newMessage = false)
                    return
                }
                if (--gapBlocksLeft <= 0) closeLetter()
            }

            Phase.REPEAT -> {
                if (--repeatBlocksLeft <= 0) {
                    counters.abortUnconfirmed++
                    resetMessage()
                    return
                }
                gapBlocks++
                if (amplitude < gapFloor) gapFloor = amplitude
                if (isRisingEdge(tone, amplitude) &&
                    gapBlocks >= MorseCode.REPEAT_EARLY_BLOCKS
                ) {
                    openElement(tone, onsetNs, clearMarks = true, newMessage = false)
                }
            }
        }
    }

    private companion object {
        const val EVENT_QUEUE_LIMIT = 4
    }
}
