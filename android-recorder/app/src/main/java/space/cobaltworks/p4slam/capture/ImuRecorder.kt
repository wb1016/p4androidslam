package space.cobaltworks.p4slam.capture

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import space.cobaltworks.p4slam.time.SessionClock
import java.io.BufferedWriter
import java.io.File
import java.io.IOException

/**
 * Logs the phone gyroscope and accelerometer at the fastest rate the platform
 * exposes, in the CSV format described in `docs/dataset-format.md`.
 *
 * Sensor events are delivered in HAL-sized batches that are not perfectly
 * ordered. Rows are therefore held for a short reorder window and written
 * oldest-first; the remainder is sorted at stop. Formatting and file I/O run on
 * a dedicated thread so the UI thread never sees the sensor rate.
 */
class ImuRecorder(context: Context) : SensorEventListener {

    data class StartStamp(val utcNs: Long, val monoNs: Long)

    data class Stats(val gyroRows: Long, val accelRows: Long, val ioErrors: Long)

    data class StopStamp(val utcNs: Long, val stats: Stats)

    private data class PendingRow(val monoNs: Long, val line: String)

    private val sensorManager =
        context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val gyro = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val accel = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

    private val lock = Any()
    private var writer: BufferedWriter? = null
    private var sensorThread: HandlerThread? = null

    @Volatile
    private var gpsTimeMs: Long = 0L

    private var rowsSinceFlush = 0
    private var gyroRows = 0L
    private var accelRows = 0L
    private var ioErrors = 0L
    private var writeFailed = false

    private val pending = ArrayList<PendingRow>(32)
    private var eventsSinceDrain = 0

    fun available(): Boolean = gyro != null && accel != null

    /** Feeds the most recent GPS fix time into every later row. */
    fun onGpsFix(timeMs: Long) {
        gpsTimeMs = timeMs
    }

    @Synchronized
    fun start(output: File): StartStamp? {
        if (!available()) return null
        output.parentFile?.mkdirs()

        val thread = HandlerThread("phone-imu").also { it.start() }
        sensorThread = thread

        synchronized(lock) {
            gyroRows = 0L
            accelRows = 0L
            ioErrors = 0L
            writeFailed = false
            rowsSinceFlush = 0
            eventsSinceDrain = 0
            pending.clear()
            writer = output.bufferedWriter(bufferSize = WRITE_BUFFER_BYTES).also {
                it.write(PhoneImuCsv.HEADER)
                it.write("\n")
            }
        }

        val handler = Handler(thread.looper)
        sensorManager.registerListener(this, gyro, SensorManager.SENSOR_DELAY_FASTEST, handler)
        sensorManager.registerListener(this, accel, SensorManager.SENSOR_DELAY_FASTEST, handler)
        return StartStamp(SessionClock.utcNowNs(), SystemClock.elapsedRealtimeNanos())
    }

    @Synchronized
    fun stop(): StopStamp {
        sensorManager.unregisterListener(this)
        sensorThread?.quitSafely()
        try {
            sensorThread?.join(JOIN_TIMEOUT_MS)
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        }
        sensorThread = null
        synchronized(lock) {
            try {
                drain(force = true)
                writer?.flush()
                writer?.close()
            } catch (_: IOException) {
                ioErrors++
            }
            writer = null
        }
        return StopStamp(SessionClock.utcNowNs(), Stats(gyroRows, accelRows, ioErrors))
    }

    override fun onSensorChanged(event: SensorEvent) {
        val monoNs = event.timestamp
        val line = when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> {
                synchronized(lock) { gyroRows++ }
                PhoneImuCsv.gyroRow(
                    SessionClock.utcFromMonoNs(monoNs),
                    monoNs,
                    gpsTimeMs * 1_000_000L,
                    event.values,
                )
            }

            Sensor.TYPE_ACCELEROMETER -> {
                synchronized(lock) { accelRows++ }
                PhoneImuCsv.accelRow(
                    SessionClock.utcFromMonoNs(monoNs),
                    monoNs,
                    gpsTimeMs * 1_000_000L,
                    event.values,
                )
            }

            else -> return
        }

        synchronized(lock) {
            if (writer == null || writeFailed) return
            pending.add(PendingRow(monoNs, line))
            if (++eventsSinceDrain >= DRAIN_INTERVAL) {
                drain(force = false)
                eventsSinceDrain = 0
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    private fun drain(force: Boolean) {
        val out = writer ?: return
        if (pending.isEmpty()) return
        try {
            pending.sortBy { it.monoNs }
            val keepFrom = if (force) pending.size
            else {
                val horizon = pending.last().monoNs - REORDER_WINDOW_NS
                pending.indexOfFirst { it.monoNs > horizon }.let {
                    if (it < 0) pending.size else it
                }
            }
            for (i in 0 until keepFrom) out.write(pending[i].line)
            if (keepFrom > 0) pending.subList(0, keepFrom).clear()
            rowsSinceFlush += keepFrom
            if (rowsSinceFlush >= FLUSH_ROWS) {
                out.flush()
                rowsSinceFlush = 0
            }
        } catch (_: IOException) {
            writeFailed = true
            ioErrors++
        }
    }

    private companion object {
        const val WRITE_BUFFER_BYTES = 64 * 1024
        const val FLUSH_ROWS = 512
        const val REORDER_WINDOW_NS = 8_000_000L
        const val DRAIN_INTERVAL = 16
        const val JOIN_TIMEOUT_MS = 1_000L
    }
}
