package space.cobaltworks.p4slam.capture

/**
 * Builds rows for `phone/imu_raw.csv` without touching Android APIs, so the
 * unit conversion is exercised by ordinary JVM tests.
 *
 * Android reports angular rate in rad/s and specific force in m/s². The file
 * contract stores deg/s and g. Gyroscope and accelerometer arrive as separate
 * streams; each row fills only its own three value columns.
 */
object PhoneImuCsv {

    const val HEADER =
        "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g"

    const val RAD_PER_SEC_TO_DPS = 57.29577951308232
    const val M_PER_SEC2_TO_G = 0.10197162129779283

    fun gyroRow(
        tsNtpNs: Long,
        tsMonoNs: Long,
        tsGpsNs: Long,
        values: FloatArray,
    ): String = buildString(96) {
        append(tsNtpNs).append(',')
        append(tsMonoNs).append(',')
        append(tsGpsNs).append(',')
        append(values[0] * RAD_PER_SEC_TO_DPS).append(',')
        append(values[1] * RAD_PER_SEC_TO_DPS).append(',')
        append(values[2] * RAD_PER_SEC_TO_DPS).append(',')
        append(",,\n")
    }

    fun accelRow(
        tsNtpNs: Long,
        tsMonoNs: Long,
        tsGpsNs: Long,
        values: FloatArray,
    ): String = buildString(96) {
        append(tsNtpNs).append(',')
        append(tsMonoNs).append(',')
        append(tsGpsNs).append(',')
        append(",,,")
        append(values[0] * M_PER_SEC2_TO_G).append(',')
        append(values[1] * M_PER_SEC2_TO_G).append(',')
        append(values[2] * M_PER_SEC2_TO_G).append('\n')
    }
}
