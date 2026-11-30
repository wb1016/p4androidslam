package space.cobaltworks.p4slam.session

import space.cobaltworks.p4slam.link.MorseCode

/**
 * Validates the attempt number echoed by the P4 and returns the 1-based request
 * index to use as the shared start anchor, or null when the echo is impossible.
 *
 * Two consistency checks are applied. The P4 cannot echo an attempt the phone
 * never sent, and it cannot have replied before that attempt's full message had
 * time to play. The second check rejects a single-symbol corruption that would
 * otherwise anchor the two recorders one attempt apart.
 */
object AckIdentity {

    fun validate(
        requestOnsetsNs: List<Long>,
        kind: MorseCode.Kind,
        ackOnsetNs: Long,
        ackAttempt: Int,
    ): Int? {
        if (ackAttempt !in 1..requestOnsetsNs.size) return null
        val command = MorseCode.Command.forAttempt(kind, ackAttempt)
        val messageNs = MorseCode.messageDurationMs(command) * 1_000_000L
        return if (requestOnsetsNs[ackAttempt - 1] + messageNs <= ackOnsetNs) {
            ackAttempt
        } else {
            null
        }
    }
}
