package space.cobaltworks.p4slam.time

import java.io.IOException
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress

/**
 * Minimal SNTPv3 client. Several samples are taken and the one with the
 * smallest round-trip time wins, because a single exchange inherits the full
 * network jitter. NTP is a convenience for this dataset, not a dependency: a
 * failed query only flags the session metadata.
 */
class SntpClient(
    private val server: String = "pool.ntp.org",
    private val samples: Int = 3,
) {

    data class Result(val offsetMs: Long, val rttMs: Long)

    @Throws(IOException::class)
    fun query(): Result {
        var best: Result? = null
        var lastFailure: Exception? = null
        repeat(samples) {
            try {
                val sample = once()
                if (best == null || sample.rttMs < best!!.rttMs) best = sample
            } catch (e: Exception) {
                lastFailure = e
            }
        }
        return best ?: throw (lastFailure as? IOException
            ?: IOException("no reply from $server"))
    }

    @Throws(IOException::class)
    private fun once(): Result {
        val address = InetAddress.getByName(server)
        DatagramSocket().use { socket ->
            socket.soTimeout = SOCKET_TIMEOUT_MS
            val request = ByteArray(PACKET_BYTES)
            request[0] = 0x1B  // leap indicator 0, version 3, client mode
            val t1 = System.currentTimeMillis()
            socket.send(DatagramPacket(request, request.size, address, NTP_PORT))
            val reply = DatagramPacket(request, request.size)
            socket.receive(reply)
            val t4 = System.currentTimeMillis()
            if (reply.length < PACKET_BYTES) throw IOException("short NTP reply")
            if ((request[0].toInt() and 0xFF) == 0) throw IOException("NTP kiss-o'-death")

            fun word(offset: Int): Long =
                ((request[offset].toLong() and 0xFF) shl 24) or
                    ((request[offset + 1].toLong() and 0xFF) shl 16) or
                    ((request[offset + 2].toLong() and 0xFF) shl 8) or
                    (request[offset + 3].toLong() and 0xFF)

            fun timestampMs(offset: Int): Long {
                val seconds = word(offset) - NTP_TO_UNIX_SECONDS
                val fractionMs = word(offset + 4) * 1_000L / (1L shl 32)
                return seconds * 1_000L + fractionMs
            }

            val t2 = timestampMs(32)  // server receive
            val t3 = timestampMs(40)  // server transmit
            return Result(ClockMath.sntpOffsetMs(t1, t2, t3, t4), t4 - t1)
        }
    }

    private companion object {
        const val NTP_PORT = 123
        const val PACKET_BYTES = 48
        const val SOCKET_TIMEOUT_MS = 5_000
        const val NTP_TO_UNIX_SECONDS = 2_208_988_800L
    }
}
