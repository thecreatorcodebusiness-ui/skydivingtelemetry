package com.example.skydiving

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.SystemClock

enum class FlightState(val code: Int, val label: String) {
    GROUND(0, "Ground"),
    CLIMB(1, "Climb"),
    FREEFALL(2, "Freefall"),
    CANOPY_OPENING(3, "CanopyOpening"),
    UNDER_CANOPY(4, "UnderCanopy"),
    LANDED(5, "Landed");

    companion object {
        fun fromCode(code: Int): FlightState =
            entries.firstOrNull { it.code == code } ?: GROUND
    }
}

data class FusedSample(
    val altitudeM: Float,
    val verticalSpeedMps: Float,
    val accelMagnitudeG: Float,
    val gyroMagnitudeDps: Float,
    val flightState: FlightState,
    val shockDetected: Boolean,
    val recommendedAccelRateHz: Int
)

class TelemetryBridge(
    context: Context,
    private val onTelemetry: (FusedSample) -> Unit
) : SensorEventListener {
    companion object {
        init {
            System.loadLibrary("skydiving_telemetry")
            System.loadLibrary("telemetry_jni")
        }

        private const val GRAVITY_MPS2 = 9.80665f
        private const val RAD_TO_DEG = 57.2957795f
        private const val ACCEL_PERIOD_NOMINAL_US = 10_000 // 100 Hz
        private const val ACCEL_PERIOD_SHOCK_US = 5_000    // 200 Hz
    }

    private external fun nativeNew(): Long
    private external fun nativePushSample(
        handle: Long,
        timestampMs: Long,
        pressureHpa: Float,
        ax: Float, ay: Float, az: Float,
        gx: Float, gy: Float, gz: Float
    ): FloatArray?
    private external fun nativeReset(handle: Long)
    private external fun nativeFree(handle: Long)

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val barometer = sensorManager.getDefaultSensor(Sensor.TYPE_PRESSURE)
    private val accelerometer = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val gyroscope = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

    private var handle: Long = nativeNew()
    private var lastPressureHpa = 1013.25f
    private var lastGyro = floatArrayOf(0f, 0f, 0f)
    private var activeAccelPeriodUs = ACCEL_PERIOD_NOMINAL_US
    private var isRunning = false

    val hasBarometer: Boolean get() = barometer != null
    val hasAccelerometer: Boolean get() = accelerometer != null
    val hasGyroscope: Boolean get() = gyroscope != null

    fun start() {
        if (isRunning || handle == 0L) return
        isRunning = true
        activeAccelPeriodUs = ACCEL_PERIOD_NOMINAL_US
        barometer?.let { sensorManager.registerListener(this, it, 20_000) }                // 50 Hz
        accelerometer?.let { sensorManager.registerListener(this, it, activeAccelPeriodUs) } // 100 Hz
        gyroscope?.let { sensorManager.registerListener(this, it, 10_000) }                // 100 Hz
    }

    fun stop() {
        if (!isRunning) return
        isRunning = false
        sensorManager.unregisterListener(this)
    }

    fun reset() {
        lastPressureHpa = 1013.25f
        lastGyro[0] = 0f
        lastGyro[1] = 0f
        lastGyro[2] = 0f
        if (handle != 0L) {
            nativeReset(handle)
        }
    }

    fun close() {
        stop()
        if (handle != 0L) {
            nativeFree(handle)
            handle = 0L
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (!isRunning || handle == 0L) return

        when (event.sensor.type) {
            Sensor.TYPE_PRESSURE -> lastPressureHpa = event.values[0]
            Sensor.TYPE_GYROSCOPE -> {
                lastGyro[0] = event.values[0] * RAD_TO_DEG
                lastGyro[1] = event.values[1] * RAD_TO_DEG
                lastGyro[2] = event.values[2] * RAD_TO_DEG
            }
            Sensor.TYPE_ACCELEROMETER -> {
                val tsMs = SystemClock.elapsedRealtime()
                val ax = event.values[0] / GRAVITY_MPS2
                val ay = event.values[1] / GRAVITY_MPS2
                val az = event.values[2] / GRAVITY_MPS2

                val fused = nativePushSample(
                    handle, tsMs, lastPressureHpa,
                    ax, ay, az,
                    lastGyro[0], lastGyro[1], lastGyro[2]
                ) ?: return

                val sample = FusedSample(
                    altitudeM = fused[0],
                    verticalSpeedMps = fused[1],
                    accelMagnitudeG = fused[2],
                    gyroMagnitudeDps = fused[3],
                    flightState = FlightState.fromCode(fused[4].toInt()),
                    shockDetected = fused[5] >= 0.5f,
                    recommendedAccelRateHz = fused[6].toInt()
                )

                val targetPeriodUs = if (sample.recommendedAccelRateHz >= 200) {
                    ACCEL_PERIOD_SHOCK_US
                } else {
                    ACCEL_PERIOD_NOMINAL_US
                }
                if (targetPeriodUs != activeAccelPeriodUs) {
                    activeAccelPeriodUs = targetPeriodUs
                    accelerometer?.let {
                        sensorManager.unregisterListener(this, it)
                        sensorManager.registerListener(this, it, activeAccelPeriodUs)
                    }
                }

                onTelemetry(sample)
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
}
