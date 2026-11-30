package space.cobaltworks.p4slam

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.Matrix
import android.graphics.SurfaceTexture
import android.os.Bundle
import android.view.Surface
import android.view.TextureView
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import space.cobaltworks.p4slam.capture.HighSpeedCamera
import space.cobaltworks.p4slam.capture.ImuRecorder
import space.cobaltworks.p4slam.link.MorseLink
import space.cobaltworks.p4slam.session.SessionOrchestrator
import space.cobaltworks.p4slam.time.GpsTimeSource
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone

class MainActivity : ComponentActivity() {

    private var orchestrator: SessionOrchestrator? = null
    private var gps: GpsTimeSource? = null

    private val status = mutableStateOf("starting…")
    private val ready = mutableStateOf(false)
    private val busy = mutableStateOf(false)
    private val recording = mutableStateOf(false)
    private val sessionName = mutableStateOf("—")
    private val previewSurface = mutableStateOf<Surface?>(null)

    @Volatile
    private var previewTexture: SurfaceTexture? = null

    private val permissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions(),
    ) { grants ->
        if (grants.values.all { it }) {
            setup()
        } else {
            status.value = "permissions denied — grant camera, microphone, and location, then restart"
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContent { RecorderScreen() }

        val required = listOf(
            Manifest.permission.CAMERA,
            Manifest.permission.RECORD_AUDIO,
            Manifest.permission.ACCESS_COARSE_LOCATION,
            Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.HIGH_SAMPLING_RATE_SENSORS,
        ).filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }

        if (required.isEmpty()) setup() else permissionLauncher.launch(required.toTypedArray())
    }

    override fun onDestroy() {
        gps?.stop()
        super.onDestroy()
    }

    private fun setup() {
        val camera = HighSpeedCamera(this)
        val imu = ImuRecorder(this)
        val link = MorseLink()

        gps = GpsTimeSource(this).also { source ->
            source.onFix = imu::onGpsFix
            source.start()
            source.lastLocation?.let { imu.onGpsFix(it.time) }
        }

        orchestrator = SessionOrchestrator(
            camera = camera,
            imu = imu,
            link = link,
            allocateSessionDirectory = ::allocateSessionDirectory,
            onState = { status.value = it },
            onSessionDirectory = { sessionName.value = it.name },
            previewSurface = { previewSurface.value },
            previewTexture = { previewTexture },
        )
        status.value = "ready — press Start to allocate a new session"
        ready.value = true
    }

    /**
     * Allocates `{UTC date}_run{NNN}` once per Start. The counter is persisted
     * so a second start in the same launch cannot overwrite the previous take,
     * and it is not truncated, so directories never collide.
     */
    private fun allocateSessionDirectory(): File {
        val preferences = getSharedPreferences("session_counter", MODE_PRIVATE)
        val run = preferences.getInt("next_run", 1)
        preferences.edit().putInt("next_run", run + 1).apply()
        val date = SimpleDateFormat("yyyyMMdd", Locale.US).apply {
            timeZone = TimeZone.getTimeZone("UTC")
        }.format(Date())
        val root = getExternalFilesDir(null) ?: filesDir
        return File(root, String.format(Locale.US, "%s_run%03d", date, run))
    }

    @Composable
    private fun RecorderScreen() {
        val currentStatus by status
        val isReady by ready
        val isBusy by busy
        val isRecording by recording
        val session by sessionName

        Column(
            modifier = Modifier.fillMaxSize().padding(16.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            Box(
                modifier = Modifier.fillMaxWidth().weight(1f),
                contentAlignment = Alignment.Center,
            ) {
                AndroidView(
                    factory = { context ->
                        TextureView(context).apply {
                            addOnLayoutChangeListener { view, _, _, _, _, _, _, _, _ ->
                                applyPreviewGeometry(view as TextureView)
                            }
                            surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                                override fun onSurfaceTextureAvailable(
                                    texture: SurfaceTexture,
                                    width: Int,
                                    height: Int,
                                ) {
                                    applyPreviewGeometry(this@apply)
                                    texture.setDefaultBufferSize(1280, 720)
                                    previewTexture = texture
                                    previewSurface.value = Surface(texture)
                                }

                                override fun onSurfaceTextureSizeChanged(
                                    texture: SurfaceTexture,
                                    width: Int,
                                    height: Int,
                                ) {
                                    applyPreviewGeometry(this@apply)
                                }

                                override fun onSurfaceTextureDestroyed(
                                    texture: SurfaceTexture,
                                ): Boolean {
                                    previewSurface.value?.release()
                                    previewSurface.value = null
                                    previewTexture = null
                                    return true
                                }

                                override fun onSurfaceTextureUpdated(texture: SurfaceTexture) = Unit
                            }
                        }
                    },
                    modifier = Modifier.aspectRatio(16f / 9f),
                )
            }

            Text("P4 SLAM Recorder", style = MaterialTheme.typography.headlineMedium)
            Text("session: $session", style = MaterialTheme.typography.bodySmall)
            Text("GPS fix: ${gps?.hasFix ?: false}", style = MaterialTheme.typography.bodySmall)
            Text(currentStatus, style = MaterialTheme.typography.bodyLarge)
            Button(
                enabled = isReady && !isBusy,
                onClick = {
                    val active = orchestrator ?: return@Button
                    busy.value = true
                    if (isRecording) {
                        active.stopSession {
                            recording.value = false
                            busy.value = false
                        }
                    } else {
                        active.startSession { started ->
                            recording.value = started
                            busy.value = false
                        }
                    }
                },
            ) {
                Text(if (isRecording) "Stop" else "Start")
            }
        }
    }

    /**
     * Display-bound preview buffers can arrive pre-rotated relative to the
     * recorded stream. The correction is derived from the view rectangle:
     * rotate a quarter turn, then scale the rotated content back over the view.
     */
    private fun applyPreviewGeometry(view: TextureView) {
        val width = view.width
        val height = view.height
        if (width == 0 || height == 0) return
        val centerX = width / 2f
        val centerY = height / 2f
        val matrix = Matrix()
        matrix.postRotate(-90f, centerX, centerY)
        matrix.postScale(width.toFloat() / height, height.toFloat() / width, centerX, centerY)
        view.setTransform(matrix)
    }
}
