// OBD2 answers from the CAN frames of the CMP stream: single frames, and
// multi-frame (ISO-TP) answers such as the VIN, reassembled per ECU. Port
// of tools/cmp_client/obd_decoder.cpp; IDs from lib/LsuObd/src/lsu_obd.h,
// PID formulas from SAE J1979.
package io.github.lsuciu70.lsucmp

/** One decoded OBD2 answer. [value] is null for text answers (VIN). */
data class ObdValue(
    val ecu: Int,
    val mode: Int,
    val pid: Int,
    val name: String,
    val value: Double?,
    val unit: String,
    val text: String,
)

object Obd {
    const val MODE_CURRENT_DATA = 0x01
    const val MODE_VEHICLE_INFO = 0x09
    private const val FIRST_RESPONSE_ID = 0x7E8
    private const val LAST_RESPONSE_ID = 0x7EF

    class Formula(
        val name: String,
        val bytes: Int,
        val scale: Double,
        val offset: Double,
        val unit: String,
    )

    /** Mode 01 PIDs with a formula: value = raw * scale + offset. */
    val MODE01 = mapOf(
        0x04 to Formula("engine load", 1, 100.0 / 255, 0.0, "%"),
        0x05 to Formula("coolant temperature", 1, 1.0, -40.0, "°C"),
        0x0B to Formula("intake manifold pressure", 1, 1.0, 0.0, "kPa"),
        0x0C to Formula("engine speed", 2, 0.25, 0.0, "rpm"),
        0x0D to Formula("vehicle speed", 1, 1.0, 0.0, "km/h"),
        0x0F to Formula("intake air temperature", 1, 1.0, -40.0, "°C"),
        0x10 to Formula("MAF air flow", 2, 0.01, 0.0, "g/s"),
        0x11 to Formula("throttle position", 1, 100.0 / 255, 0.0, "%"),
        0x1F to Formula("run time since start", 2, 1.0, 0.0, "s"),
        0x21 to Formula("distance with MIL on", 2, 1.0, 0.0, "km"),
        0x23 to Formula("fuel rail pressure", 2, 0.1, 0.0, "bar"),  // 10 kPa per bit
        0x30 to Formula("warm-ups since codes cleared", 1, 1.0, 0.0, ""),
        0x31 to Formula("distance since codes cleared", 2, 1.0, 0.0, "km"),
        0x2F to Formula("fuel level", 1, 100.0 / 255, 0.0, "%"),
        0x33 to Formula("barometric pressure", 1, 1.0, 0.0, "kPa"),
        0x42 to Formula("control module voltage", 2, 0.001, 0.0, "V"),
        0x45 to Formula("relative throttle position", 1, 100.0 / 255, 0.0, "%"),
        0x46 to Formula("ambient air temperature", 1, 1.0, -40.0, "°C"),
        0x49 to Formula("accelerator pedal D", 1, 100.0 / 255, 0.0, "%"),
        0x4A to Formula("accelerator pedal E", 1, 100.0 / 255, 0.0, "%"),
        0x4C to Formula("commanded throttle actuator", 1, 100.0 / 255, 0.0, "%"),
        0x5C to Formula("engine oil temperature", 1, 1.0, -40.0, "°C"),
    )

    /**
     * Data bytes of a mode 01 PID's answer (SAE J1979), 0 if not known here;
     * splits a multi-PID answer. Same table as lib/LsuObd/src/lsu_obd.h.
     */
    fun mode01DataLength(pid: Int): Int = when {
        pid % 0x20 == 0 -> 4
        pid in LEN4 -> 4
        pid in LEN2 -> 2
        pid in LEN1 -> 1
        else -> 0
    }

    private val LEN4 = setOf(0x01, 0x02, 0x41, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B,
        0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x3B, 0x4F, 0x50)
    private val LEN2 = setOf(0x03, 0x0C, 0x10, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B,
        0x1F, 0x21, 0x22, 0x23, 0x31, 0x32, 0x3C, 0x3D, 0x3E, 0x3F, 0x42, 0x43, 0x44, 0x4D, 0x4E,
        0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5D, 0x5E)
    private val LEN1 = setOf(0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0D, 0x0E, 0x0F,
        0x11, 0x12, 0x13, 0x1C, 0x1D, 0x1E, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x33, 0x45, 0x46, 0x47,
        0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x51, 0x52, 0x5A, 0x5B, 0x5C, 0x5F)

    fun isResponseId(id: Int, extended: Boolean) =
        !extended && id in FIRST_RESPONSE_ID..LAST_RESPONSE_ID
}

class ObdDecoder {
    private class Pending(val length: Int) {
        var nextSeq = 1
        val data = ArrayList<Byte>()
    }

    private val pending = HashMap<Int, Pending>()  // by response ID

    /**
     * Feeds one CAN frame; returns the values of the answer it completes
     * (several for a multi-PID mode 01 answer), empty otherwise.
     */
    fun feed(f: CanFrame): List<ObdValue> {
        if (!Obd.isResponseId(f.id, f.extended) || f.rtr || f.dataLength < 1) return emptyList()
        val d = f.data
        val n = f.dataLength
        when (u8(d, 0) shr 4) {
            0 -> {  // single frame
                val len = u8(d, 0) and 0x0F
                if (len == 0 || len + 1 > n) return emptyList()
                pending.remove(f.id)
                return describe(f.id, d.copyOfRange(1, 1 + len))
            }
            1 -> {  // first frame
                if (n < 2) return emptyList()
                val p = Pending(((u8(d, 0) and 0x0F) shl 8) or u8(d, 1))
                for (i in 2 until n) p.data.add(d[i])
                pending[f.id] = p
                return emptyList()
            }
            2 -> {  // consecutive frame
                val p = pending[f.id] ?: return emptyList()
                if ((u8(d, 0) and 0x0F) != p.nextSeq) {  // lost a frame: give up
                    pending.remove(f.id)
                    return emptyList()
                }
                p.nextSeq = (p.nextSeq + 1) and 0x0F
                for (i in 1 until n) p.data.add(d[i])
                if (p.data.size < p.length) return emptyList()
                pending.remove(f.id)
                return describe(f.id, p.data.subList(0, p.length).toByteArray())
            }
            else -> return emptyList()
        }
    }

    private fun describe(ecu: Int, r: ByteArray): List<ObdValue> {
        if (r.size < 2 || u8(r, 0) < 0x40 || u8(r, 0) == 0x7F) return emptyList()  // negative: skip
        val mode = u8(r, 0) - 0x40
        if (mode != Obd.MODE_CURRENT_DATA) return listOf(value(ecu, mode, u8(r, 1), r.copyOfRange(2, r.size)))
        // Mode 01: one or more (PID, data) pairs, split by the PIDs' known
        // lengths; an unknown PID takes the rest.
        val out = mutableListOf<ObdValue>()
        var pos = 1
        while (pos < r.size) {
            val pid = u8(r, pos)
            var len = Obd.mode01DataLength(pid)
            val last = len == 0 || pos + 1 + len >= r.size
            if (len == 0 || pos + 1 + len > r.size) len = r.size - pos - 1
            out += value(ecu, mode, pid, r.copyOfRange(pos + 1, pos + 1 + len))
            if (last) break
            pos += 1 + len
        }
        return out
    }

    private fun value(ecu: Int, mode: Int, pid: Int, v: ByteArray): ObdValue {
        special(ecu, mode, pid, v)?.let { return it }
        if (mode == Obd.MODE_CURRENT_DATA) {
            val f = Obd.MODE01[pid]
            if (f != null && v.size >= f.bytes) {
                val raw = if (f.bytes == 1) u8(v, 0).toDouble() else u16(v, 0).toDouble()
                val value = raw * f.scale + f.offset
                return ObdValue(ecu, mode, pid, f.name, value, f.unit, format(value))
            }
        }
        if (mode == Obd.MODE_VEHICLE_INFO && pid == 0x02 && v.isNotEmpty()) {
            // First value byte: number of data items.
            val vin = v.drop(1).filter { it in 0x20..0x7E }.map { it.toInt().toChar() }.joinToString("")
            return ObdValue(ecu, mode, pid, "VIN", null, "", vin)
        }
        return ObdValue(ecu, mode, pid, "PID %02X %02X".format(mode, pid), null, "",
            v.joinToString(" ") { "%02X".format(it) })
    }

    /**
     * PIDs with more than one value, or not a number (SAE J1979), as in
     * tools/cmp_client/obd_decoder.cpp. For sensor lists [ObdValue.value] is
     * the first sensor present; for 01 01 it is the DTC count.
     */
    private fun special(ecu: Int, mode: Int, pid: Int, v: ByteArray): ObdValue? {
        fun text(name: String, value: Double?, unit: String, t: String) = ObdValue(ecu, mode, pid, name, value, unit, t)
        if (mode == Obd.MODE_CURRENT_DATA) when (pid) {
            0x01 -> if (v.size >= 2) {
                val dtc = u8(v, 0) and 0x7F
                val mil = if (u8(v, 0) and 0x80 != 0) "ON" else "off"
                val diesel = if (u8(v, 1) and 0x08 != 0) ", diesel" else ""
                return text("MIL and DTC count", dtc.toDouble(), "", "MIL $mil, $dtc DTC(s)$diesel")
            }
            0x67 -> if (v.size >= 3) return sensors("coolant temperature (sensors)", ecu, mode, pid, v, 2, 1, 1.0)
            0x77 -> if (v.size >= 5) return sensors("charge air cooler temperature", ecu, mode, pid, v, 4, 1, 1.0)
            0x78 -> if (v.size >= 9) return sensors("exhaust gas temperature", ecu, mode, pid, v, 4, 2, 0.1)
        }
        if (mode == Obd.MODE_VEHICLE_INFO && v.isNotEmpty()) when (pid) {
            0x04 -> {  // count + 16 ASCII characters per calibration ID
                val ids = (1 until v.size - 15 step 16).joinToString(", ") { at ->
                    v.copyOfRange(at, at + 16).filter { it in 0x20..0x7E }.map { it.toInt().toChar() }.joinToString("")
                }
                return text("calibration ID", null, "", ids)
            }
            0x06 -> return text("CVN", null, "", v.drop(1).joinToString(" ") { "%02X".format(it) })
        }
        return null
    }

    /** Temperatures of the sensors flagged in v[0] (bit i = sensor i+1), (raw * scale) - 40. */
    private fun sensors(name: String, ecu: Int, mode: Int, pid: Int, v: ByteArray, count: Int, width: Int,
                        scale: Double): ObdValue {
        val temps = (0 until count).mapNotNull { i ->
            val at = 1 + i * width
            if (u8(v, 0) and (1 shl i) == 0 || at + width > v.size) null
            else (i + 1) to ((if (width == 1) u8(v, at) else u16(v, at)) * scale - 40)
        }
        val t = if (temps.isEmpty()) "no sensor" else temps.joinToString(", ") { (s, c) -> "sensor $s ${format(c)} °C" }
        return ObdValue(ecu, mode, pid, name, temps.firstOrNull()?.second, "°C", t)
    }

    private fun format(v: Double) =
        if (v == Math.floor(v) && Math.abs(v) < 1e9) "%.0f".format(v) else "%.1f".format(v)
}
