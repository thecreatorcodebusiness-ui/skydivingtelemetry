package com.example.skydiving

import android.graphics.Color
import android.os.Bundle
import android.widget.Button
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import java.util.Locale

class MainActivity : AppCompatActivity() {

    private lateinit var bridge: TelemetryBridge
    private var isRunning = false
    private var shockCount = 0

    private lateinit var flightStateView: TextView
    private lateinit var altitudeView: TextView
    private lateinit var vspeedView: TextView
    private lateinit var accelView: TextView
    private lateinit var gyroView: TextView
    private lateinit var shockView: TextView
    private lateinit var statusView: TextView
    private lateinit var toggleButton: Button
    private lateinit var resetButton: Button

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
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

        bridge = TelemetryBridge(this) { sample ->
            runOnUiThread { renderSample(sample) }
        }

        val missing = mutableListOf<String>()
        if (!bridge.hasBarometer) missing.add("Barometer")
        if (!bridge.hasAccelerometer) missing.add("Accelerometer")
        if (!bridge.hasGyroscope) missing.add("Gyroscope")

        statusView.text = if (missing.isEmpty()) {
            "Ready (all sensors detected)"
        } else {
            "Missing sensors: ${missing.joinToString(", ")}"
        }

        toggleButton.setOnClickListener {
            if (isRunning) {
                stopTelemetry()
            } else {
                startTelemetry()
            }
        }

        resetButton.setOnClickListener {
            bridge.reset()
            shockCount = 0
            renderDefaults()
        }

        renderDefaults()
    }

    private fun startTelemetry() {
        isRunning = true
        bridge.start()
        toggleButton.text = getString(R.string.btn_stop)
        statusView.text = getString(R.string.status_running)
    }

    private fun stopTelemetry() {
        isRunning = false
        bridge.stop()
        toggleButton.text = getString(R.string.btn_start)
        statusView.text = getString(R.string.status_stopped)
    }

    private fun renderDefaults() {
        flightStateView.text = FlightState.GROUND.label
        flightStateView.setTextColor(stateColor(FlightState.GROUND))
        altitudeView.text = "0.0 m"
        vspeedView.text = "+0.00 m/s"
        accelView.text = "0.00 g (100 Hz)"
        gyroView.text = "0.00 deg/s"
        shockView.text = "0 (none)"
    }

    private fun renderSample(sample: FusedSample) {
        if (sample.shockDetected) {
            shockCount += 1
        }
        flightStateView.text = sample.flightState.label
        flightStateView.setTextColor(stateColor(sample.flightState))
        altitudeView.text = String.format(Locale.US, "%.1f m", sample.altitudeM)
        vspeedView.text = String.format(Locale.US, "%+.2f m/s", sample.verticalSpeedMps)
        accelView.text = String.format(
            Locale.US,
            "%.2f g (%d Hz)",
            sample.accelMagnitudeG,
            sample.recommendedAccelRateHz
        )
        gyroView.text = String.format(Locale.US, "%.2f deg/s", sample.gyroMagnitudeDps)
        shockView.text = if (sample.shockDetected) {
            "$shockCount (SHOCK ACTIVE)"
        } else {
            "$shockCount"
        }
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
        bridge.close()
        super.onDestroy()
    }
}
