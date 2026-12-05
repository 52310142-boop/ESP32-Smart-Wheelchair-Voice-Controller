package com.liu.wheelchair

// Wheelchair Monitor - caregiver app (MONITORING ONLY: it reads status, it can never drive the chair)
//
// Reads http://<ESP32 IP>/status every second and shows: connection, alerts, motion, speed,
// obstacle distances, sensor errors, voice state and GPS (with "Open in Maps").
// New alert (E-STOP, obstacle, sensor error, connection lost) -> red banner + vibration.
//
// No extra libraries needed: uses HttpURLConnection + org.json (both built into Android).

import android.content.Context
import android.content.Intent
import android.graphics.Color
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.VibrationEffect
import android.os.Vibrator
import android.view.View
import android.view.inputmethod.InputMethodManager
import android.widget.Button
import android.widget.EditText
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import org.json.JSONObject
import java.net.HttpURLConnection
import java.net.URL
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit

class MainActivity : AppCompatActivity() {

    private val ui = Handler(Looper.getMainLooper())
    private var poller: ScheduledExecutorService? = null
    @Volatile private var baseUrl = ""
    private var monitoring = false
    private var lastOkMs = 0L
    private var mapUrl = ""
    private var lastAlert = ""

    private lateinit var etIp: EditText
    private lateinit var btnConnect: Button
    private lateinit var tvConn: TextView
    private lateinit var tvAlert: TextView
    private lateinit var tvMotion: TextView
    private lateinit var tvSpeed: TextView
    private lateinit var tvFront: TextView
    private lateinit var tvRear: TextView
    private lateinit var tvVoice: TextView
    private lateinit var tvGps: TextView
    private lateinit var tvCoords: TextView
    private lateinit var btnMap: Button
    private lateinit var tvUpdated: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        // keep content out from under the status / navigation bars (Android 15 edge-to-edge)
        val root = findViewById<View>(R.id.root)
        ViewCompat.setOnApplyWindowInsetsListener(root) { v, insets ->
            val b = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            v.setPadding(b.left, b.top, b.right, b.bottom)
            insets
        }

        etIp = findViewById(R.id.etIp)
        btnConnect = findViewById(R.id.btnConnect)
        tvConn = findViewById(R.id.tvConn)
        tvAlert = findViewById(R.id.tvAlert)
        tvMotion = findViewById(R.id.tvMotion)
        tvSpeed = findViewById(R.id.tvSpeed)
        tvFront = findViewById(R.id.tvFront)
        tvRear = findViewById(R.id.tvRear)
        tvVoice = findViewById(R.id.tvVoice)
        tvGps = findViewById(R.id.tvGps)
        tvCoords = findViewById(R.id.tvCoords)
        btnMap = findViewById(R.id.btnMap)
        tvUpdated = findViewById(R.id.tvUpdated)

        val prefs = getSharedPreferences("wheelchair", Context.MODE_PRIVATE)
        etIp.setText(prefs.getString("ip", ""))

        btnConnect.setOnClickListener {
            if (monitoring) {
                stopMonitoring()
            } else {
                val ip = etIp.text.toString().trim()
                    .removePrefix("http://").removePrefix("https://").trimEnd('/')
                if (ip.isEmpty()) {
                    Toast.makeText(this, "Enter the IP shown on the wheelchair screen", Toast.LENGTH_LONG).show()
                    return@setOnClickListener
                }
                prefs.edit().putString("ip", ip).apply()
                baseUrl = "http://$ip"
                hideKeyboard()
                startMonitoring()
            }
        }

        btnMap.setOnClickListener {
            if (mapUrl.isNotEmpty()) startActivity(Intent(Intent.ACTION_VIEW, Uri.parse(mapUrl)))
        }

        showDisconnected("Not connected")
    }

    // ------------------------------------------------------------------ polling
    private fun startMonitoring() {
        monitoring = true
        btnConnect.text = "Disconnect"
        etIp.isEnabled = false
        tvConn.text = "Connecting to $baseUrl ..."
        tvConn.setBackgroundColor(Color.parseColor("#B8860B"))
        lastOkMs = System.currentTimeMillis()
        startPoller()
    }

    private fun stopMonitoring() {
        monitoring = false
        stopPoller()
        btnConnect.text = "Connect"
        etIp.isEnabled = true
        showDisconnected("Not connected")
    }

    private fun startPoller() {
        stopPoller()
        poller = Executors.newSingleThreadScheduledExecutor().also {
            it.scheduleWithFixedDelay({ fetchStatus() }, 0, 1, TimeUnit.SECONDS)
        }
    }

    private fun stopPoller() {
        poller?.shutdownNow()
        poller = null
    }

    // runs on the background thread
    private fun fetchStatus() {
        try {
            val conn = URL("$baseUrl/status").openConnection() as HttpURLConnection
            conn.connectTimeout = 2000
            conn.readTimeout = 2000
            val text = conn.inputStream.bufferedReader().use { it.readText() }
            conn.disconnect()
            val json = JSONObject(text)
            ui.post { if (monitoring) showStatus(json) }
        } catch (e: Exception) {
            ui.post { if (monitoring) onFetchFailed() }
        }
    }

    // ------------------------------------------------------------------ display
    private fun showStatus(j: JSONObject) {
        lastOkMs = System.currentTimeMillis()
        tvConn.text = "CONNECTED  -  $baseUrl"
        tvConn.setBackgroundColor(Color.parseColor("#2E7D32"))

        val motion = j.optString("motion", "?")
        val estop = j.optBoolean("estop")
        tvMotion.text = if (estop) "EMERGENCY STOP" else motion
        tvMotion.setBackgroundColor(
            when {
                estop -> Color.parseColor("#C62828")
                motion == "STOPPED" -> Color.parseColor("#424242")
                else -> Color.parseColor("#1565C0")
            }
        )
        tvSpeed.text = "Speed: ${j.optInt("speed")} / 255"

        tvFront.text = sensorText("Front", j.optInt("front_cm", -1),
            j.optBoolean("obstacle_front"), j.optBoolean("front_sensor_ok", true))
        tvFront.setTextColor(sensorColor(j.optBoolean("obstacle_front"), j.optBoolean("front_sensor_ok", true)))
        tvRear.text = sensorText("Rear", j.optInt("rear_cm", -1),
            j.optBoolean("obstacle_rear"), j.optBoolean("rear_sensor_ok", true))
        tvRear.setTextColor(sensorColor(j.optBoolean("obstacle_rear"), j.optBoolean("rear_sensor_ok", true)))

        tvVoice.text = when {
            !j.optBoolean("voice_ok") -> "Voice: OFF"
            j.optBoolean("voice_listening") -> "Voice: LISTENING   (last: ${j.optString("last_voice")})"
            else -> "Voice: waiting for \"Hi ESP\"   (last: ${j.optString("last_voice")})"
        }

        val gpsAlive = j.optBoolean("gps_alive")
        val fix = j.optBoolean("gps_fix")
        val sats = j.optInt("sats")
        mapUrl = if (fix) j.optString("map", "") else ""
        btnMap.isEnabled = mapUrl.isNotEmpty()
        when {
            !gpsAlive -> { tvGps.text = "GPS: module not responding"; tvCoords.text = "" }
            !fix -> { tvGps.text = "GPS: searching for satellites ($sats seen)"; tvCoords.text = "Location not available yet (works outdoors)" }
            else -> {
                tvGps.text = "GPS: FIX OK  ($sats satellites, ${"%.1f".format(j.optDouble("kmh"))} km/h)"
                tvCoords.text = "Lat ${"%.6f".format(j.optDouble("lat"))}   Lon ${"%.6f".format(j.optDouble("lon"))}"
            }
        }

        tvUpdated.text = "Wi-Fi signal: ${j.optInt("wifi_rssi")} dBm   |   chair uptime: ${formatUptime(j.optLong("uptime_s"))}"

        // alerts
        val alerts = mutableListOf<String>()
        if (estop) alerts += "EMERGENCY STOP is active"
        if (!j.optBoolean("front_sensor_ok", true)) alerts += "Front sensor ERROR"
        if (!j.optBoolean("rear_sensor_ok", true)) alerts += "Rear sensor ERROR"
        if (j.optBoolean("obstacle_front") && j.optBoolean("front_sensor_ok", true)) alerts += "Obstacle in FRONT"
        if (j.optBoolean("obstacle_rear") && j.optBoolean("rear_sensor_ok", true)) alerts += "Obstacle BEHIND"
        setAlert(alerts.joinToString("\n"))
    }

    private fun onFetchFailed() {
        val secs = (System.currentTimeMillis() - lastOkMs) / 1000
        if (secs >= 5) {
            showDisconnected("CONNECTION LOST (${secs}s)  -  retrying $baseUrl")
            setAlert("Lost connection to the wheelchair.\nCheck that the phone and the chair are on the same Wi-Fi.")
        }
    }

    private fun showDisconnected(msg: String) {
        tvConn.text = msg
        tvConn.setBackgroundColor(Color.parseColor("#C62828"))
        if (!monitoring) {
            tvMotion.text = "-"
            tvMotion.setBackgroundColor(Color.parseColor("#424242"))
            setAlert("")
        }
    }

    private fun setAlert(text: String) {
        if (text.isEmpty()) {
            tvAlert.visibility = View.GONE
        } else {
            tvAlert.text = text
            tvAlert.visibility = View.VISIBLE
            if (text != lastAlert) vibrate()              // only buzz when something new happens
        }
        lastAlert = text
    }

    private fun sensorText(name: String, cm: Int, close: Boolean, ok: Boolean) = when {
        !ok -> "$name: SENSOR ERROR"
        cm < 0 -> "$name: clear (> 400 cm)"
        close -> "$name: $cm cm  -  OBSTACLE"
        else -> "$name: $cm cm"
    }

    private fun sensorColor(close: Boolean, ok: Boolean) = when {
        !ok -> Color.parseColor("#C62828")
        close -> Color.parseColor("#E65100")
        else -> Color.parseColor("#1B5E20")
    }

    private fun formatUptime(s: Long) = "%d:%02d:%02d".format(s / 3600, (s / 60) % 60, s % 60)

    @Suppress("DEPRECATION")
    private fun vibrate() {
        val v = getSystemService(Context.VIBRATOR_SERVICE) as? Vibrator ?: return
        if (Build.VERSION.SDK_INT >= 26) v.vibrate(VibrationEffect.createOneShot(400, VibrationEffect.DEFAULT_AMPLITUDE))
        else v.vibrate(400)
    }

    private fun hideKeyboard() {
        val imm = getSystemService(Context.INPUT_METHOD_SERVICE) as InputMethodManager
        imm.hideSoftInputFromWindow(etIp.windowToken, 0)
    }

    // ------------------------------------------------------------------ lifecycle
    // Polls only while the app is on screen (saves battery). Re-opens the connection on return.
    override fun onResume() {
        super.onResume()
        if (monitoring) startPoller()
    }

    override fun onPause() {
        super.onPause()
        stopPoller()
    }
}
