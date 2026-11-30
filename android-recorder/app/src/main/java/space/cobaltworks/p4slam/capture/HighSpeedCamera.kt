package space.cobaltworks.p4slam.capture

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.SurfaceTexture
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraConstrainedHighSpeedCaptureSession
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.params.StreamConfigurationMap
import android.media.MediaRecorder
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import android.util.Range
import android.util.Size
import android.view.Surface
import space.cobaltworks.p4slam.time.SessionClock
import java.io.File
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Constrained-high-speed Camera2 recorder: H.264 in MP4 at 240 fps.
 *
 * The capture size is probed from the device rather than assumed. Candidates
 * are tried in order and a fixed `[240, 240]` frame-rate range is preferred,
 * because a wide range lets the camera's auto-exposure fall to a lower rate
 * mid-session and break the constant frame grid. If no fixed range exists, any
 * range whose upper bound is 240 is accepted and reported in the metadata.
 *
 * The viewfinder is stream 0 and the recorder stream 1, matching the order in
 * which the camera HAL expects a preview-led pipeline. A HAL that
 * rate-decimates a single stream index then decimates the preview rather than
 * the recorder. Some devices reject a preview plus recording high-speed
 * session; that case is retried with the recorder alone so the take is not
 * lost, and `phone/meta.json` records `preview: "unsupported"`.
 *
 * Electronic and optical stabilization are switched off. EIS crops and moves
 * the principal point per frame, which invalidates both the pinhole calibration
 * and the VIO bearing model.
 */
class HighSpeedCamera(private val context: Context) {

    data class CaptureConfig(val width: Int, val height: Int, val fpsRange: Range<Int>)

    data class Stamp(val utcNs: Long, val monoNs: Long)

    private val manager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager

    private var camera: CameraDevice? = null
    private var session: CameraConstrainedHighSpeedCaptureSession? = null
    private var mediaRecorder: MediaRecorder? = null

    @Volatile
    private var captureConfig: CaptureConfig? = null

    @Volatile
    private var stabilization = "unknown"

    @Volatile
    private var previewState = "off"

    fun configSummary(): String = captureConfig?.let {
        "${it.width}x${it.height}@[${it.fpsRange.lower},${it.fpsRange.upper}]"
    } ?: "unavailable"

    fun stabilizationSummary(): String = stabilization

    fun previewSummary(): String = previewState

    fun videoFileName(): String {
        val config = captureConfig ?: probeConfig()
        val width = config?.width ?: FALLBACK_WIDTH
        val height = config?.height ?: FALLBACK_HEIGHT
        return "video_${width}x${height}_$FPS.mp4"
    }

    /** Blocking camera/session setup. Returns false and reports a reason on failure. */
    @SuppressLint("MissingPermission")
    fun prepare(
        output: File,
        previewSurface: Surface?,
        previewTexture: SurfaceTexture?,
        onError: (String) -> Unit,
    ): Boolean {
        previewState = "off"
        val cameraId = findBackHighSpeedCamera()
            ?: return failed(onError, "no back camera with constrained high-speed support")
        val config = probeConfig()
            ?: return failed(onError, "no candidate size reaches $FPS fps")
        captureConfig = config

        if (previewSurface != null && previewTexture != null) {
            // A constrained-high-speed session validates every surface against
            // the camera's high-speed size list. A SurfaceTexture defaults to
            // the view size, which is normally absent from that list; use the
            // resolved capture size instead.
            previewTexture.setDefaultBufferSize(config.width, config.height)
        }

        val characteristics = manager.getCameraCharacteristics(cameraId)
        val eisModes =
            characteristics.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES)
        val oisModes =
            characteristics.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION)
        val eisOff = eisModes?.contains(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF) == true
        val oisOff = oisModes?.contains(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF) == true
        stabilization =
            "eis=${if (eisOff) "off" else "unsupported"}," +
                "ois=${if (oisOff) "off" else "unsupported"}"

        output.parentFile?.mkdirs()
        val recorder = MediaRecorder(context)
        try {
            recorder.setVideoSource(MediaRecorder.VideoSource.SURFACE)
            recorder.setOutputFormat(MediaRecorder.OutputFormat.MPEG_4)
            recorder.setOutputFile(output.absolutePath)
            recorder.setVideoEncoder(MediaRecorder.VideoEncoder.H264)
            recorder.setVideoSize(config.width, config.height)
            recorder.setVideoFrameRate(FPS)
            recorder.setVideoEncodingBitRate(BITRATE)
            recorder.setOrientationHint(0)
            recorder.prepare()
        } catch (e: Exception) {
            recorder.release()
            return failed(onError, "MediaRecorder prepare failed: $e")
        }
        mediaRecorder = recorder

        val recorderSurface = recorder.surface
        if (recorderSurface == null) {
            close()
            return failed(onError, "MediaRecorder produced no surface")
        }

        val opened = CountDownLatch(1)
        val reported = AtomicBoolean(false)
        fun finishFailure(message: String) {
            if (reported.compareAndSet(false, true)) onError(message)
            opened.countDown()
        }

        try {
            manager.openCamera(cameraId, object : CameraDevice.StateCallback() {
                override fun onOpened(device: CameraDevice) {
                    camera = device

                    fun openSession(withPreview: Boolean) {
                        val targets =
                            if (withPreview && previewSurface != null) {
                                listOf(previewSurface, recorderSurface)
                            } else {
                                listOf(recorderSurface)
                            }
                        try {
                            @Suppress("DEPRECATION")
                            device.createConstrainedHighSpeedCaptureSession(
                                targets,
                                object : CameraCaptureSession.StateCallback() {
                                    override fun onConfigured(created: CameraCaptureSession) {
                                        val highSpeed =
                                            created as CameraConstrainedHighSpeedCaptureSession
                                        session = highSpeed
                                        val builder = device.createCaptureRequest(
                                            CameraDevice.TEMPLATE_RECORD
                                        ).apply {
                                            targets.forEach { addTarget(it) }
                                            set(
                                                CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE,
                                                config.fpsRange,
                                            )
                                            if (eisOff) {
                                                set(
                                                    CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                                                    CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF,
                                                )
                                            }
                                            if (oisOff) {
                                                set(
                                                    CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                                                    CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF,
                                                )
                                            }
                                        }
                                        @Suppress("DEPRECATION")
                                        val requests = highSpeed.createHighSpeedRequestList(builder.build())
                                        @Suppress("DEPRECATION")
                                        highSpeed.setRepeatingBurst(requests, null, null)
                                        if (withPreview) previewState = "on"
                                        reported.set(true)
                                        opened.countDown()
                                    }

                                    override fun onConfigureFailed(failed: CameraCaptureSession) {
                                        if (withPreview) {
                                            Log.w(TAG, "preview+record rejected; retrying recorder only")
                                            previewState = "unsupported"
                                            openSession(false)
                                        } else {
                                            finishFailure("high-speed session configuration failed")
                                        }
                                    }
                                },
                                null,
                            )
                        } catch (t: Throwable) {
                            Log.w(TAG, "high-speed session rejected: $t")
                            if (withPreview) {
                                previewState = "unsupported"
                                openSession(false)
                            } else {
                                finishFailure("high-speed session configuration failed: $t")
                            }
                        }
                    }

                    openSession(previewSurface != null)
                }

                override fun onDisconnected(device: CameraDevice) {
                    finishFailure("camera disconnected")
                    close()
                }

                override fun onError(device: CameraDevice, error: Int) {
                    finishFailure("camera error $error")
                    close()
                }
            }, Handler(Looper.getMainLooper()))
        } catch (e: Exception) {
            close()
            return failed(onError, "openCamera failed: $e")
        }

        if (!opened.await(PREPARE_TIMEOUT_MS, TimeUnit.MILLISECONDS)) {
            finishFailure("camera prepare timeout")
            close()
            return false
        }
        if (session == null) {
            close()
            return false
        }
        return true
    }

    fun startRecording(): Stamp? {
        val recorder = mediaRecorder ?: return null
        return try {
            recorder.start()
            Stamp(SessionClock.utcNowNs(), SystemClock.elapsedRealtimeNanos())
        } catch (_: Exception) {
            null
        }
    }

    fun stopRecording(): Stamp? {
        val recorder = mediaRecorder ?: return null
        val stamp = Stamp(SessionClock.utcNowNs(), SystemClock.elapsedRealtimeNanos())
        try {
            recorder.stop()
        } catch (_: Exception) {
            // A take that never produced a frame throws here; still release.
        }
        return stamp
    }

    fun close() {
        try {
            session?.close()
        } catch (_: Exception) {
        }
        try {
            camera?.close()
        } catch (_: Exception) {
        }
        try {
            mediaRecorder?.release()
        } catch (_: Exception) {
        }
        session = null
        camera = null
        mediaRecorder = null
    }

    private fun findBackHighSpeedCamera(): String? {
        for (id in manager.cameraIdList) {
            val characteristics = manager.getCameraCharacteristics(id)
            if (characteristics.get(CameraCharacteristics.LENS_FACING) !=
                CameraCharacteristics.LENS_FACING_BACK
            ) {
                continue
            }
            val capabilities =
                characteristics.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES)
            if (capabilities?.contains(
                    CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_CONSTRAINED_HIGH_SPEED_VIDEO
                ) == true
            ) {
                return id
            }
        }
        return null
    }

    private fun probeConfig(): CaptureConfig? {
        val cameraId = findBackHighSpeedCamera() ?: return null
        val map = manager.getCameraCharacteristics(cameraId)
            .get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP) ?: return null

        for (candidate in SIZE_CANDIDATES) {
            val range = highSpeedRange(map, candidate, fixedOnly = true) ?: continue
            return CaptureConfig(candidate.width, candidate.height, range)
        }
        for (candidate in SIZE_CANDIDATES) {
            val range = highSpeedRange(map, candidate, fixedOnly = false) ?: continue
            Log.w(TAG, "${candidate.width}x${candidate.height} $range is not fixed at $FPS fps")
            return CaptureConfig(candidate.width, candidate.height, range)
        }
        return null
    }

    private fun highSpeedRange(
        map: StreamConfigurationMap,
        size: Size,
        fixedOnly: Boolean,
    ): Range<Int>? {
        if (map.highSpeedVideoSizes.none { it == size }) return null
        val ranges = map.getHighSpeedVideoFpsRangesFor(size)
        return if (fixedOnly) {
            ranges.firstOrNull { it.lower == FPS && it.upper == FPS }
        } else {
            ranges.firstOrNull { it.upper == FPS && it.lower <= FPS }
        }
    }

    private fun failed(onError: (String) -> Unit, message: String): Boolean {
        onError(message)
        return false
    }

    private companion object {
        const val TAG = "P4SlamCamera"
        const val FPS = 240
        const val BITRATE = 50_000_000
        const val PREPARE_TIMEOUT_MS = 8_000L
        const val FALLBACK_WIDTH = 1280
        const val FALLBACK_HEIGHT = 720

        /** Probed in order; the first acceptable size wins. */
        val SIZE_CANDIDATES = listOf(
            Size(1280, 720),
            Size(1920, 1080),
            Size(640, 480),
        )
    }
}
