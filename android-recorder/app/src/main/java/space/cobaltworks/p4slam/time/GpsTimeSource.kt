package space.cobaltworks.p4slam.time

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Looper

/**
 * Keeps the device's latest GPS fix. The fix time is a UTC timestamp that does
 * not depend on the network, so it is logged beside the NTP-derived time and
 * lets the composer bound NTP error. GPS is optional; without a fix the column
 * stays zero.
 */
class GpsTimeSource(context: Context) : LocationListener {

    private val manager =
        context.getSystemService(Context.LOCATION_SERVICE) as LocationManager

    @Volatile
    var lastLocation: Location? = null
        private set

    @Volatile
    var hasFix: Boolean = false
        private set

    /** Invoked for every new fix with the fix time in UTC milliseconds. */
    @Volatile
    var onFix: ((Long) -> Unit)? = null

    @SuppressLint("MissingPermission")
    fun start() {
        try {
            manager.requestLocationUpdates(
                LocationManager.GPS_PROVIDER,
                MIN_INTERVAL_MS,
                0f,
                this,
                Looper.getMainLooper(),
            )
        } catch (_: SecurityException) {
            // The activity asks for location permission before calling setup();
            // if the user declined, the UI simply reports no fix.
        }
    }

    fun stop() {
        manager.removeUpdates(this)
    }

    override fun onLocationChanged(location: Location) {
        lastLocation = location
        hasFix = true
        onFix?.invoke(location.time)
    }

    override fun onProviderDisabled(provider: String) {
        hasFix = false
    }

    private companion object {
        const val MIN_INTERVAL_MS = 1_000L
    }
}
