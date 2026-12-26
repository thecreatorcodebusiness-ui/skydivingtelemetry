package com.example.skydiving

import android.graphics.Color
import android.os.Bundle
import android.util.Log
import android.widget.Button
import android.widget.ScrollView
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import java.io.PrintWriter
import java.io.StringWriter
import java.util.Locale

class MainActivity : AppCompatActivity() {

    companion object {
        private const val TAG = "MainActivity"
    }

    private var bridge: TelemetryBridge? = null
    private var isRunning = false
    private var shockCount = 0

    private var flightStateView: TextView? = null
    private var altitudeView: TextView? = null
    private var vspeedView: TextView? = null
    private var accelView: TextView? = null
    private var gyroView: TextView? = null
    private var shockView: TextView? = null
    private var statusView: TextView? = null
    private var toggleButton: Button? = null
    private var resetButton: Button? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val previousHandler = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { thread, throwable ->
            Log.e(TAG, "Uncaught exception on thread ${thread.name}", throwable)
            runOnUiThread {
                try {
                    showErrorScreen("Uncaught Exception (${thread.name})", throwable)
                } catch (_: Throwable) {
                    previousHandler?.uncaughtException(thread, throwable)
                }
            }
        }

        try {
            setContentView(R.layout.activity_main)

            flightStateView = findViewById(R.id.tvFlightState)
            altitudeView = findViewById(R.id.tvAltitude)
            vspeedView = findViewById(R.id.tvVspeed)
            accelView = findViewById(R.id.tvAccel)
            gyroView = findViewById(R.id.tvGyro)
            shockView = findViewById(R.id.tvShock)
            statusView = findViewById(R.id.tvStatus)
            toggleButton = findViewById(R.id.btnToggle)
            resetButton = findViewById(R.id.btnReset)

            val telemetryBridge = TelemetryBridge(this) { sample ->
                runOnUiThread { renderSample(sample) }
            }
            bridge = telemetryBridge

            val notes = mutableListOf<String>()
            if (!telemetryBridge.hasSensorService) {
                notes.add("SensorManager unavailable")
            } else {
                val missing = mutableListOf<String>()
                if (!telemetryBridge.hasBarometer) missing.add("Barometer")
                if (!telemetryBridge.hasAccelerometer) missing.add("Accelerometer")
                if (!telemetryBridge.hasGyroscope) missing.add("Gyroscope")
                if (missing.isEmpty()) {
                    notes.add("Ready (all sensors detected)")
                } else {
                    notes.add("Missing sensors: ${missing.joinToString(", ")}")
                }
            }

            if (!telemetryBridge.isNativeReady) {
                val err = telemetryBridge.lastError ?: "Unknown native initialization error"
                notes.add("Native ERROR: $err")
                toggleButton?.isEnabled = false
                resetButton?.isEnabled = false
            }

            statusView?.text = notes.joinToString("\n")

            toggleButton?.setOnClickListener {
                if (isRunning) {
                    stopTelemetry()
                } else {
                    startTelemetry()
                }
            }

            resetButton?.setOnClickListener {
                bridge?.reset()
                shockCount = 0
                renderDefaults()
            }

            renderDefaults()
        } catch (t: Throwable) {
            Log.e(TAG, "Startup error in onCreate", t)
            showErrorScreen("Startup Error", t)
        }
    }

    private fun startTelemetry() {
        val currentBridge = bridge
        if (currentBridge == null || !currentBridge.isNativeReady) {
            statusView?.text = currentBridge?.lastError ?: "Native engine unavailable"
            return
        }
        val started = currentBridge.start()
        if (started) {
            isRunning = true
            toggleButton?.text = getString(R.string.btn_stop)
            val missingBaroNote = if (!currentBridge.hasBarometer) " (no barometer: pressure fixed at 1013.25 hPa)" else ""
            statusView?.text = getString(R.string.status_running) + missingBaroNote
        } else {
            isRunning = false
            statusView?.text = currentBridge.lastError ?: "Failed to start telemetry"
        }
    }

    private fun stopTelemetry() {
        isRunning = false
        bridge?.stop()
        toggleButton?.text = getString(R.string.btn_start)
        statusView?.text = getString(R.string.status_stopped)
    }

    private fun renderDefaults() {
        flightStateView?.text = FlightState.GROUND.label
        flightStateView?.setTextColor(stateColor(FlightState.GROUND))
        altitudeView?.text = "0.0 m"
        vspeedView?.text = "+0.00 m/s"
        accelView?.text = "0.00 g (100 Hz)"
        gyroView?.text = "0.00 deg/s"
        shockView?.text = "0 (none)"
    }

    private fun renderSample(sample: FusedSample) {
        if (sample.shockDetected) {
            shockCount += 1
        }
        flightStateView?.text = sample.flightState.label
        flightStateView?.setTextColor(stateColor(sample.flightState))
        altitudeView?.text = String.format(Locale.US, "%.1f m", sample.altitudeM)
        vspeedView?.text = String.format(Locale.US, "%+.2f m/s", sample.verticalSpeedMps)
        accelView?.text = String.format(
            Locale.US,
            "%.2f g (%d Hz)",
            sample.accelMagnitudeG,
            sample.recommendedAccelRateHz
        )
        gyroView?.text = String.format(Locale.US, "%.2f deg/s", sample.gyroMagnitudeDps)
        shockView?.text = if (sample.shockDetected) {
            "$shockCount (SHOCK ACTIVE)"
        } else {
            "$shockCount"
        }
    }

    private fun showErrorScreen(title: String, throwable: Throwable) {
        val sw = StringWriter()
        throwable.printStackTrace(PrintWriter(sw))
        val scroll = ScrollView(this).apply {
            setBackgroundColor(Color.parseColor("#121417"))
        }
        val tv = TextView(this).apply {
            setPadding(40, 48, 40, 48)
            setTextColor(Color.parseColor("#FF8A80"))
            textSize = 13f
            setTextIsSelectable(true)
            text = "$title\n\n${sw}"
        }
        scroll.addView(tv)
        setContentView(scroll)
    }

    private fun stateColor(state: FlightState): Int = when (state) {
        FlightState.GROUND -> Color.parseColor("#90A4AE")
        FlightState.CLIMB -> Color.parseColor("#42A5F5")
        FlightState.FREEFALL -> Color.parseColor("#EF5350")
        FlightState.CANOPY_OPENING -> Color.parseColor("#FFA726")
        FlightState.UNDER_CANOPY -> Color.parseColor("#66BB6A")
        FlightState.LANDED -> Color.parseColor("#AB47BC")
    }

    override fun onPause() {
        super.onPause()
        if (isRunning) {
            stopTelemetry()
        }
    }

    override fun onDestroy() {
        bridge?.close()
        bridge = null
        super.onDestroy()
    }
}
