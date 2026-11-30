package space.cobaltworks.p4slam.link

import kotlin.math.PI
import kotlin.math.sin

/**
 * Two-tone Morse command link shared with the firmware.
 *
 * A symbol is one fixed-length element: a dot is 6 kHz, a dash is 3 kHz. Every
 * command is sent as one letter, a repeat gap, then the same letter again; the
 * receiver accepts a message only when both copies agree. The letter itself
 * carries the attempt number, so a retry names the emission the P4 anchored on
 * and both sides can choose the same start boundary.
 *
 * The physical constants mirror `firmware/main/audio/morse_decoder.*`. Changing
 * one side without the other breaks the link.
 */
object MorseCode {

    const val SAMPLE_RATE = 48_000
    const val BLOCK_SAMPLES = 240                 // 5 ms analysis block
    const val BIN_3K = 15
    const val BIN_6K = 30

    const val TONE_HIGH = 800f                    // ADC counts, upper threshold
    const val TONE_LOW = 100f                     // ADC counts, quiet threshold
    const val EDGE_GAIN = 2.0f
    const val TONE_RATIO_DB = 6.0f

    const val ELEMENT_BLOCKS = 16                 // 80 ms
    const val VOTE_FIRST_BLOCK = 2
    const val VOTE_LAST_BLOCK = 13
    const val MIN_VOTES = 8
    const val MAX_NOISE_BLOCKS = 8
    const val MIN_GAP_BLOCKS = 4
    const val LETTER_CLOSE_BLOCKS = 24
    const val MAX_ELEMENTS = 3

    const val REPEAT_EARLY_BLOCKS = 60
    const val REPEAT_LATE_BLOCKS = 110

    const val RX_LATENCY_NS = 5_000_000L
    const val TX_LATENCY_NS = 2_000_000L

    const val ELEMENT_MS = 80
    const val ELEMENT_GAP_MS = 60
    const val REPEAT_GAP_MS = 500
    const val TONE_AMPLITUDE = 8_000f

    const val TURNAROUND_QUIET_NS = 500_000_000L
    const val TURNAROUND_MAX_WAIT_NS = 1_000_000_000L
    const val REVERB_MUTE_NS = 300_000_000L

    enum class Kind { START, END }

    /** A request syllable. The attempt index is the identity echoed by the P4. */
    enum class Command(
        val kind: Kind,
        val attempt: Int,
        /** true = dot (6 kHz), false = dash (3 kHz). */
        val symbols: List<Boolean>,
    ) {
        START_1(Kind.START, 1, listOf(true, true, true)),     // S
        START_2(Kind.START, 2, listOf(true, true, false)),    // U
        START_3(Kind.START, 3, listOf(false, false, false)),  // O
        END_1(Kind.END, 1, listOf(true)),                     // E
        END_2(Kind.END, 2, listOf(false, true)),              // N
        END_3(Kind.END, 3, listOf(false, false, true));       // G

        companion object {
            fun forAttempt(kind: Kind, attempt: Int): Command {
                val slots = entries.filter { it.kind == kind }
                return slots[(attempt - 1).coerceIn(0, slots.lastIndex)]
            }
        }
    }

    fun samplesDurationNs(samples: Long): Long =
        samples * 1_000_000_000L / SAMPLE_RATE

    fun decode(symbols: List<Boolean>): Command? =
        Command.entries.firstOrNull { it.symbols == symbols }

    fun messageDurationMs(command: Command): Int {
        val letterMs = command.symbols.size * (ELEMENT_MS + ELEMENT_GAP_MS) - ELEMENT_GAP_MS
        return 2 * letterMs + REPEAT_GAP_MS
    }

    private val waveformCache = HashMap<Command, ShortArray>()

    /**
     * PCM waveform for a complete request: letter, repeat gap, letter. Results
     * are cached because constructing one costs over a million sine calls and
     * commands repeat across sessions.
     */
    fun waveform(command: Command): ShortArray = synchronized(waveformCache) {
        waveformCache.getOrPut(command) { render(command) }
    }

    private fun render(command: Command): ShortArray {
        val out = ShortArray(messageDurationMs(command) * SAMPLE_RATE / 1_000)
        var cursor = 0

        fun appendTone(frequencyHz: Double, durationMs: Int) {
            val count = durationMs * SAMPLE_RATE / 1_000
            for (i in 0 until count) {
                out[cursor++] =
                    (TONE_AMPLITUDE * sin(2.0 * PI * frequencyHz * i / SAMPLE_RATE))
                        .toInt().toShort()
            }
        }

        fun appendSilence(durationMs: Int) {
            cursor += durationMs * SAMPLE_RATE / 1_000
        }

        repeat(2) { copy ->
            command.symbols.forEachIndexed { index, dot ->
                appendTone(if (dot) 6_000.0 else 3_000.0, ELEMENT_MS)
                if (index < command.symbols.lastIndex) appendSilence(ELEMENT_GAP_MS)
            }
            if (copy == 0) appendSilence(REPEAT_GAP_MS)
        }
        return out
    }
}
