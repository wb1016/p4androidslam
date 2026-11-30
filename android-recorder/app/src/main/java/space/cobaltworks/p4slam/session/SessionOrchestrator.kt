package space.cobaltworks.p4slam.session

import android.graphics.SurfaceTexture
import android.os.Handler
import android.os.Looper
import android.view.Surface
import space.cobaltworks.p4slam.capture.HighSpeedCamera
import space.cobaltworks.p4slam.capture.ImuRecorder
import space.cobaltworks.p4slam.link.MorseCode
import space.cobaltworks.p4slam.link.MorseLink
import space.cobaltworks.p4slam.time.ClockMath
import space.cobaltworks.p4slam.time.SessionClock
import space.cobaltworks.p4slam.time.SntpClient
import java.io.File
import java.util.concurrent.Executors

/**
 * Orchestrates one take:
 *
 * 1. query NTP (best effort) and pin the session clock;
 * 2. verify sensors and open the camera before spending acoustic exchanges;
 * 3. send Start attempts until the P4 echoes one;
 * 4. derive the shared 500 ms boundary from the echoed request's onset;
 * 5. start the IMU log and video at that boundary;
 * 6. on stop, send End attempts, finish both streams, and write metadata.
 *
 * If no Start echo arrives after three attempts the take is aborted: without
 * the P4 IMU there is no ground truth. An End is still sent so a P4 that did
 * hear an earlier attempt stops rather than recording alone, and the abort is
 * recorded in `phone/meta.json`.
 */
class SessionOrchestrator(
    private val camera: HighSpeedCamera,
    private val imu: ImuRecorder,
    private val link: MorseLink,
    private val allocateSessionDirectory: () -> File,
    private val onState: (String) -> Unit,
    private val onSessionDirectory: (File) -> Unit = {},
    private val previewSurface: () -> Surface? = { null },
    private val previewTexture: () -> SurfaceTexture? = { null },
) {

    private enum class Phase { IDLE, STARTING, RECORDING, STOPPING }

    private val mainHandler = Handler(Looper.getMainLooper())
    private val worker = Executors.newSingleThreadExecutor { runnable ->
        Thread(runnable, "session-control")
    }

    @Volatile
    private var phase = Phase.IDLE

    private var sessionDirectory: File? = null

    private var handshakeOk = false
    private var ntpOk = false
    private var startAttempts = 0
    private var stopAttempts = 0
    private var startAckAttempt = 0
    private var stopAckAttempt = 0
    private var abortReason: String? = null
    private var boundaryLatenessMs = 0L

    private var startEmitUtcNs = 0L
    private var startAckUtcNs = 0L
    private var boundaryUtcNs = 0L
    private var stopEmitUtcNs = 0L
    private var stopAckUtcNs = 0L

    private var videoStartUtcNs = 0L
    private var videoStartMonoNs = 0L
    private var videoEndUtcNs = 0L
    private var imuStartUtcNs = 0L
    private var imuStartMonoNs = 0L
    private var imuEndUtcNs = 0L
    private var imuStats = ImuRecorder.Stats(0, 0, 0)

    fun startSession(onReady: (Boolean) -> Unit) {
        if (phase != Phase.IDLE) {
            mainHandler.post { onReady(false) }
            return
        }
        phase = Phase.STARTING
        val directory = allocateSessionDirectory()
        sessionDirectory = directory
        onSessionDirectory(directory)
        resetState()

        worker.execute {
            val started = try {
                runStart()
            } catch (e: Exception) {
                onState("start failed: $e")
                false
            }
            if (!started) {
                sendStopToP4()
                teardown()
                writeMeta()
                phase = Phase.IDLE
            }
            mainHandler.post { onReady(started) }
        }
    }

    fun stopSession(onFinished: () -> Unit = {}) {
        if (phase != Phase.RECORDING) {
            mainHandler.post { onFinished() }
            return
        }
        phase = Phase.STOPPING
        worker.execute {
            try {
                runStop()
            } finally {
                teardown()
                writeMeta()
                phase = Phase.IDLE
                onState("stopped")
                mainHandler.post { onFinished() }
            }
        }
    }

    private fun runStart(): Boolean {
        val directory = sessionDirectory ?: return false
        val phoneDirectory = File(directory, "phone").apply { mkdirs() }

        onState("syncing NTP…")
        try {
            val result = SntpClient().query()
            SessionClock.ntpOffsetMs = result.offsetMs
            SessionClock.ntpRttMs = result.rttMs
            SessionClock.ntpOk = true
            ntpOk = true
        } catch (_: Exception) {
            SessionClock.ntpOk = false
            ntpOk = false
            onState("NTP unavailable — continuing on device clock (flagged)")
        }
        SessionClock.pin()

        if (!imu.available()) {
            onState("no gyroscope or accelerometer — aborting before handshake")
            return false
        }

        onState("opening camera…")
        val prepared = camera.prepare(
            File(phoneDirectory, camera.videoFileName()),
            previewSurface(),
            previewTexture(),
        ) { message -> onState("camera: $message") }
        if (!prepared) {
            onState("camera unavailable — aborting before handshake")
            return false
        }

        link.start()
        val requestOnsets = ArrayList<Long>(ATTEMPTS)
        for (attempt in 1..ATTEMPTS) {
            onState("sending start request $attempt/$ATTEMPTS…")
            requestOnsets.add(
                link.send(MorseCode.Command.forAttempt(MorseCode.Kind.START, attempt))
            )
            startAttempts = attempt
            val ack = link.awaitAck(MorseCode.Kind.START, ACK_TIMEOUT_MS)
            if (ack == null) {
                onState("no echo from P4 — retrying…")
                continue
            }
            val index = AckIdentity.validate(
                requestOnsets,
                MorseCode.Kind.START,
                ack.onsetUtcNs,
                ack.command.attempt,
            )
            if (index == null) {
                onState("inconsistent echo of attempt ${ack.command.attempt} — ignoring")
                continue
            }
            startEmitUtcNs = requestOnsets[index - 1]
            startAckUtcNs = ack.onsetUtcNs
            startAckAttempt = index
            handshakeOk = true
            break
        }
        return finishStart(phoneDirectory)
    }

    private fun finishStart(phoneDirectory: File): Boolean {
        if (!handshakeOk) {
            startEmitUtcNs = 0L
            abortReason = "no-echo-after-$startAttempts-attempts"
            onState("no echo after $startAttempts attempts — aborting")
            return false
        }

        boundaryUtcNs = ClockMath.nextBoundaryAfter(startEmitUtcNs + START_GUARD_NS)
        onState("waiting for start boundary…")
        awaitBoundary(boundaryUtcNs)
        boundaryLatenessMs =
            (SessionClock.utcNowNs() - boundaryUtcNs).coerceAtLeast(0L) / 1_000_000L
        if (boundaryLatenessMs > LATE_WARNING_MS) {
            onState("started $boundaryLatenessMs ms after the boundary (flagged)")
        }

        val imuStart = imu.start(File(phoneDirectory, "imu_raw.csv"))
        if (imuStart == null) {
            onState("IMU failed to start — aborting")
            return false
        }
        imuStartUtcNs = imuStart.utcNs
        imuStartMonoNs = imuStart.monoNs

        val videoStart = camera.startRecording()
        videoStartUtcNs = videoStart?.utcNs ?: 0L
        videoStartMonoNs = videoStart?.monoNs ?: 0L
        if (videoStart == null) {
            onState("MediaRecorder start failed — aborting")
            return false
        }

        phase = Phase.RECORDING
        onState("recording (boundary ${boundaryUtcNs / 1_000_000_000})")
        return true
    }

    private fun runStop() {
        sendEndRequests("sending stop request")
        videoEndUtcNs = camera.stopRecording()?.utcNs ?: 0L
        val imuStop = imu.stop()
        imuEndUtcNs = imuStop.utcNs
        imuStats = imuStop.stats
    }

    private fun sendEndRequests(prefix: String) {
        val requestOnsets = ArrayList<Long>(ATTEMPTS)
        for (attempt in 1..ATTEMPTS) {
            onState("$prefix $attempt/$ATTEMPTS…")
            requestOnsets.add(
                link.send(MorseCode.Command.forAttempt(MorseCode.Kind.END, attempt))
            )
            stopAttempts = attempt
            val ack = link.awaitAck(MorseCode.Kind.END, ACK_TIMEOUT_MS) ?: continue
            val index = AckIdentity.validate(
                requestOnsets,
                MorseCode.Kind.END,
                ack.onsetUtcNs,
                ack.command.attempt,
            ) ?: continue
            stopEmitUtcNs = requestOnsets[index - 1]
            stopAckUtcNs = ack.onsetUtcNs
            stopAckAttempt = index
            return
        }
    }

    private fun sendStopToP4() {
        if (startAttempts == 0) return
        try {
            sendEndRequests("start failed — sending stop to the P4")
        } catch (_: Exception) {
        }
    }

    private fun teardown() {
        try {
            camera.close()
        } catch (_: Exception) {
        }
        try {
            imu.stop()
        } catch (_: Exception) {
        }
        try {
            link.stop()
        } catch (_: Exception) {
        }
    }

    private fun awaitBoundary(targetNs: Long) {
        while (true) {
            val remaining = targetNs - SessionClock.utcNowNs()
            if (remaining <= 0L) return
            if (remaining > COARSE_WINDOW_NS) {
                Thread.sleep((remaining - COARSE_WINDOW_NS) / 1_000_000L)
            } else {
                Thread.yield()
            }
        }
    }

    private fun resetState() {
        handshakeOk = false
        ntpOk = false
        startAttempts = 0
        stopAttempts = 0
        startAckAttempt = 0
        stopAckAttempt = 0
        abortReason = null
        boundaryLatenessMs = 0L
        startEmitUtcNs = 0L
        startAckUtcNs = 0L
        boundaryUtcNs = 0L
        stopEmitUtcNs = 0L
        stopAckUtcNs = 0L
        videoStartUtcNs = 0L
        videoStartMonoNs = 0L
        videoEndUtcNs = 0L
        imuStartUtcNs = 0L
        imuStartMonoNs = 0L
        imuEndUtcNs = 0L
        imuStats = ImuRecorder.Stats(0, 0, 0)
    }

    private fun writeMeta() {
        val directory = sessionDirectory ?: return
        val phoneDirectory = File(directory, "phone")
        if (!phoneDirectory.exists()) return

        fun mono(utcNs: Long): Long =
            if (utcNs == 0L) 0L else SessionClock.monoFromUtcNs(utcNs)

        val rx = link.decoderStats()
        val text = buildString(2_048) {
            append("{\n")
            append("  \"device\": \"phone\",\n")
            append("  \"handshake_ok\": $handshakeOk,\n")
            append("  \"ntp_ok\": $ntpOk,\n")
            append("  \"camera_config\": ").append(json(camera.configSummary())).append(",\n")
            append("  \"stabilization\": ").append(json(camera.stabilizationSummary())).append(",\n")
            append("  \"preview\": ").append(json(camera.previewSummary())).append(",\n")
            append("  \"s_attempts\": $startAttempts,\n")
            append("  \"s_emit_utc_ns\": $startEmitUtcNs,\n")
            append("  \"s_emit_mono_ns\": ${mono(startEmitUtcNs)},\n")
            append("  \"s_ack_recv_utc_ns\": $startAckUtcNs,\n")
            append("  \"s_ack_recv_mono_ns\": ${mono(startAckUtcNs)},\n")
            append("  \"start_boundary_utc_ns\": $boundaryUtcNs,\n")
            append("  \"start_boundary_mono_ns\": ${mono(boundaryUtcNs)},\n")
            append("  \"start_boundary_lateness_ms\": $boundaryLatenessMs,\n")
            append("  \"e_attempts\": $stopAttempts,\n")
            append("  \"e_emit_utc_ns\": $stopEmitUtcNs,\n")
            append("  \"e_emit_mono_ns\": ${mono(stopEmitUtcNs)},\n")
            append("  \"e_ack_recv_utc_ns\": $stopAckUtcNs,\n")
            append("  \"e_ack_recv_mono_ns\": ${mono(stopAckUtcNs)},\n")
            append("  \"video_start_utc_ns\": $videoStartUtcNs,\n")
            append("  \"video_start_mono_ns\": $videoStartMonoNs,\n")
            append("  \"video_end_utc_ns\": $videoEndUtcNs,\n")
            append("  \"imu_start_utc_ns\": $imuStartUtcNs,\n")
            append("  \"imu_start_mono_ns\": $imuStartMonoNs,\n")
            append("  \"imu_end_utc_ns\": $imuEndUtcNs,\n")
            append("  \"imu_gyro_rows\": ${imuStats.gyroRows},\n")
            append("  \"imu_accel_rows\": ${imuStats.accelRows},\n")
            append("  \"imu_io_errors\": ${imuStats.ioErrors},\n")
            append("  \"ntp_offset_ms\": ${SessionClock.ntpOffsetMs},\n")
            append("  \"ntp_rtt_ms\": ${SessionClock.ntpRttMs},\n")
            append("  \"s_ack_attempt\": $startAckAttempt,\n")
            append("  \"e_ack_attempt\": $stopAckAttempt,\n")
            append("  \"abort_reason\": ")
                .append(abortReason?.let(::json) ?: "null")
                .append(",\n")
            append("  \"morse_rx\": {\n")
            append("    \"blocks\": ${rx.blocks},\n")
            append("    \"blocks_muted\": ${rx.blocksMuted},\n")
            append("    \"elements\": ${rx.elements},\n")
            append("    \"letters\": ${rx.letters},\n")
            append("    \"messages\": ${rx.messages},\n")
            append("    \"edges\": ${rx.edges},\n")
            append("    \"peak_amp\": ${rx.peakAmp},\n")
            append("    \"abort_votes\": ${rx.abortVotes},\n")
            append("    \"abort_noise\": ${rx.abortNoise},\n")
            append("    \"abort_symbols\": ${rx.abortSymbols},\n")
            append("    \"abort_letter\": ${rx.abortLetter},\n")
            append("    \"abort_unconfirmed\": ${rx.abortUnconfirmed},\n")
            append("    \"abort_mismatch\": ${rx.abortMismatch}\n")
            append("  },\n")
            append("  \"audio_effects\": ").append(json(link.audioEffects().summary())).append(",\n")
            append("  \"format\": \"phone-session-v0\"\n")
            append("}\n")
        }

        try {
            File(phoneDirectory, "meta.json").writeText(text)
        } catch (_: Exception) {
        }
    }

    private fun json(value: String): String = buildString(value.length + 8) {
        append('"')
        for (character in value) {
            when (character) {
                '"' -> append("\\\"")
                '\\' -> append("\\\\")
                '\n' -> append("\\n")
                '\r' -> append("\\r")
                '\t' -> append("\\t")
                else -> if (character < ' ') {
                    append("\\u").append(character.code.toString(16).padStart(4, '0'))
                } else {
                    append(character)
                }
            }
        }
        append('"')
    }

    private companion object {
        const val ATTEMPTS = 3
        const val START_GUARD_NS = 4_000_000_000L
        const val ACK_TIMEOUT_MS = 2_500L
        const val LATE_WARNING_MS = 100L
        const val COARSE_WINDOW_NS = 20_000_000L
    }
}
