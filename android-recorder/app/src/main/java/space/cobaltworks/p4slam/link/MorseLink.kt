package space.cobaltworks.p4slam.link

import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioManager
import android.media.AudioRecord
import android.media.AudioTrack
import android.media.MediaRecorder
import android.media.audiofx.AcousticEchoCanceler
import android.media.audiofx.AudioEffect
import android.media.audiofx.AutomaticGainControl
import android.media.audiofx.NoiseSuppressor
import android.os.SystemClock
import space.cobaltworks.p4slam.time.SessionClock

/**
 * Phone end of the acoustic command link: a 48 kHz player for requests and a
 * microphone thread running the [MorseDecoder] on the P4's replies.
 *
 * The link is half duplex. Before transmitting, [send] waits until no inbound
 * tone has been seen for [MorseCode.TURNAROUND_QUIET_NS] (bounded by
 * [MorseCode.TURNAROUND_MAX_WAIT_NS]). The decoder is muted from transmission
 * start through the speaker tail and its message state is dropped when the
 * mute expires, so our own playback can never be mistaken for the reply.
 *
 * Noise suppression and echo cancellation are disabled when the ROM exposes
 * them: echo cancellation subtracts our own speaker and would erase exactly
 * the window in which the reply arrives. Automatic gain is left untouched but
 * reported in the session metadata.
 */
class MorseLink {

    data class AudioEffects(val noiseSuppression: String, val echoCancellation: String, val gain: String) {
        fun summary(): String =
            "ns=$noiseSuppression,aec=$echoCancellation,agc=$gain"
    }

    private val decoder = MorseDecoder(clockUtcNs = {
        SessionClock.utcFromMonoNs(SystemClock.elapsedRealtimeNanos())
    })

    private var captureThread: Thread? = null

    @Volatile
    private var running = false

    @Volatile
    private var transmitEndUtcNs = 0L

    @Volatile
    private var effects = AudioEffects("unknown", "unknown", "unknown")

    private var attachedEffects: List<AudioEffect> = emptyList()

    fun audioEffects(): AudioEffects = effects

    fun decoderStats(): MorseDecoder.Stats = decoder.stats()

    fun start() {
        if (running) return
        decoder.resetSession()
        transmitEndUtcNs = 0L
        running = true
        captureThread = Thread(::captureLoop, "morse-capture").also { it.start() }
    }

    fun stop() {
        running = false
        captureThread?.join(CAPTURE_JOIN_MS)
        captureThread = null
    }

    /**
     * Emits a request after the half-duplex turn-around gate. Blocks for the
     * duration of the message and returns the emission onset in UTC ns.
     */
    fun send(command: MorseCode.Command): Long {
        waitForQuietChannel()

        val pcm = MorseCode.waveform(command)
        val durationNs = MorseCode.messageDurationMs(command) * 1_000_000L
        decoder.muteUntil(SessionClock.utcNowNs() + durationNs + MorseCode.REVERB_MUTE_NS)

        val track = AudioTrack(
            AudioAttributes.Builder()
                .setUsage(AudioAttributes.USAGE_ASSISTANCE_SONIFICATION)
                .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
                .build(),
            AudioFormat.Builder()
                .setSampleRate(MorseCode.SAMPLE_RATE)
                .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                .setChannelMask(AudioFormat.CHANNEL_OUT_MONO)
                .build(),
            pcm.size * 2,
            AudioTrack.MODE_STATIC,
            AudioManager.AUDIO_SESSION_ID_GENERATE,
        )
        try {
            track.write(pcm, 0, pcm.size)
            val onsetUtcNs = SessionClock.utcNowNs() + MorseCode.TX_LATENCY_NS
            track.play()
            Thread.sleep(MorseCode.messageDurationMs(command).toLong() + DRAIN_MARGIN_MS)
            track.stop()
            return onsetUtcNs
        } finally {
            track.release()
            transmitEndUtcNs = SessionClock.utcNowNs()
            decoder.muteUntil(transmitEndUtcNs + MorseCode.REVERB_MUTE_NS)
            decoder.resetMessageAfterMute()
        }
    }

    /**
     * Waits for the P4's echo of a request of [kind]. The echoed command names
     * the attempt the P4 anchored on; the caller validates that identity.
     */
    fun awaitAck(kind: MorseCode.Kind, timeoutMs: Long): MorseDecoder.Event? {
        val deadline = SystemClock.elapsedRealtimeNanos() + timeoutMs * 1_000_000L
        while (SystemClock.elapsedRealtimeNanos() < deadline) {
            val event = decoder.poll()
            if (event == null) {
                Thread.sleep(POLL_SLEEP_MS)
                continue
            }
            if (event.onsetUtcNs < transmitEndUtcNs) continue
            if (event.command.kind != kind) continue
            return event
        }
        return null
    }

    private fun waitForQuietChannel() {
        val startedNs = SessionClock.utcNowNs()
        while (SessionClock.utcNowNs() - startedNs < MorseCode.TURNAROUND_MAX_WAIT_NS) {
            val lastTone = decoder.lastInboundToneNs()
            if (lastTone <= 0L) return
            val now = SessionClock.utcNowNs()
            if (now >= lastTone + MorseCode.TURNAROUND_QUIET_NS) return
            Thread.sleep(TURNAROUND_POLL_MS)
        }
    }

    private fun captureLoop() {
        val minimum = AudioRecord.getMinBufferSize(
            MorseCode.SAMPLE_RATE,
            AudioFormat.CHANNEL_IN_MONO,
            AudioFormat.ENCODING_PCM_16BIT,
        )
        try {
            val record = AudioRecord(
                MediaRecorder.AudioSource.MIC,
                MorseCode.SAMPLE_RATE,
                AudioFormat.CHANNEL_IN_MONO,
                AudioFormat.ENCODING_PCM_16BIT,
                maxOf(minimum, MIN_CAPTURE_BUFFER),
            )
            if (record.state != AudioRecord.STATE_INITIALIZED) {
                effects = AudioEffects("no-record", "no-record", "no-record")
                record.release()
                return
            }
            applyCaptureEffects(record)
            record.startRecording()
            val buffer = ShortArray(MorseCode.BLOCK_SAMPLES * 4)
            while (running) {
                val read = record.read(buffer, 0, buffer.size)
                if (read > 0) {
                    decoder.feed(buffer, read)
                } else if (read < 0) {
                    Thread.sleep(READ_RETRY_MS)
                }
            }
            try {
                record.stop()
            } catch (_: Exception) {
            }
            record.release()
            attachedEffects.forEach {
                try {
                    it.release()
                } catch (_: Throwable) {
                }
            }
            attachedEffects = emptyList()
        } catch (_: Exception) {
            // A dead capture thread must not crash the app. The handshake then
            // times out and the session is aborted with a recorded reason.
        }
    }

    private fun applyCaptureEffects(record: AudioRecord) {
        val attached = ArrayList<AudioEffect>(3)
        var ns = "n/a"
        var aec = "n/a"
        var agc = "n/a"

        try {
            val effect = NoiseSuppressor.create(record.audioSessionId)
            if (effect == null) {
                ns = "unsupported"
            } else {
                val result = effect.setEnabled(false)
                ns = if (result == AudioEffect.SUCCESS) "off" else "on(rc=$result)"
                attached.add(effect)
            }
        } catch (e: Throwable) {
            ns = "error:$e"
        }

        try {
            val effect = AcousticEchoCanceler.create(record.audioSessionId)
            if (effect == null) {
                aec = "unsupported"
            } else {
                val result = effect.setEnabled(false)
                aec = if (result == AudioEffect.SUCCESS) "off" else "on(rc=$result)"
                attached.add(effect)
            }
        } catch (e: Throwable) {
            aec = "error:$e"
        }

        try {
            val effect = AutomaticGainControl.create(record.audioSessionId)
            if (effect == null) {
                agc = "unsupported"
            } else {
                agc = if (effect.enabled) "on" else "off"
                attached.add(effect)
            }
        } catch (e: Throwable) {
            agc = "error:$e"
        }

        attachedEffects = attached
        effects = AudioEffects(ns, aec, agc)
    }

    private companion object {
        const val DRAIN_MARGIN_MS = 100L
        const val POLL_SLEEP_MS = 5L
        const val TURNAROUND_POLL_MS = 20L
        const val READ_RETRY_MS = 50L
        const val CAPTURE_JOIN_MS = 500L
        const val MIN_CAPTURE_BUFFER = 8_192
    }
}
