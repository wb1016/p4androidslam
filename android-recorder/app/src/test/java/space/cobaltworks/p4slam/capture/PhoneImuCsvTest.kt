package space.cobaltworks.p4slam.capture

import org.junit.Assert.assertEquals
import org.junit.Test

class PhoneImuCsvTest {

    private fun fields(row: String): List<String> = row.trim().split(",")

    @Test
    fun gyroRowsConvertRadiansPerSecondToDegreesPerSecond() {
        val row = PhoneImuCsv.gyroRow(
            tsNtpNs = 1_700_000_000_000_000_000L,
            tsMonoNs = 42L,
            tsGpsNs = 84L,
            values = floatArrayOf(
                (Math.PI / 2).toFloat(),
                (-Math.PI).toFloat(),
                0.0f,
            ),
        )
        val cells = fields(row)
        assertEquals(9, cells.size)
        assertEquals(90.0, cells[3].toDouble(), 1e-4)
        assertEquals(-180.0, cells[4].toDouble(), 1e-4)
        assertEquals(0.0, cells[5].toDouble(), 1e-6)
        assertEquals(listOf("", "", ""), cells.subList(6, 9))
        assertEquals("1700000000000000000", cells[0])
        assertEquals("42", cells[1])
        assertEquals("84", cells[2])
    }

    @Test
    fun accelRowsConvertMetersPerSecondSquaredToG() {
        val gravity = 9.80665f
        val cells = fields(
            PhoneImuCsv.accelRow(1L, 2L, 3L, floatArrayOf(gravity, 0.0f, -gravity))
        )
        assertEquals(9, cells.size)
        assertEquals(listOf("", "", ""), cells.subList(3, 6))
        assertEquals(1.0, cells[6].toDouble(), 1e-6)
        assertEquals(0.0, cells[7].toDouble(), 1e-6)
        assertEquals(-1.0, cells[8].toDouble(), 1e-6)
    }

    @Test
    fun headerMatchesTheDatasetContract() {
        assertEquals(
            "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g",
            PhoneImuCsv.HEADER,
        )
    }

    @Test
    fun conversionConstantsMatchTheirDefinitions() {
        assertEquals(180.0 / Math.PI, PhoneImuCsv.RAD_PER_SEC_TO_DPS, 1e-9)
        assertEquals(1.0 / 9.80665, PhoneImuCsv.M_PER_SEC2_TO_G, 1e-9)
    }
}
