package com.example.skydiving

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.SystemClock
import android.util.Log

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
        private const val TAG = "TelemetryBridge"
        private const val GRAVITY_MPS2 = 9.80665f
        private const val RAD_TO_DEG = 57.2957795f
        private const val ACCEL_PERIOD_NOMINAL_US = 10_000 // 100 Hz
        private const val ACCEL_PERIOD_SHOCK_US = 5_000    // 200 Hz

        @Volatile
        private var librariesLoaded: Boolean = false

        @Volatile
        var libraryLoadError: String? = null
            private set

        @Synchronized
        fun ensureLibrariesLoaded(): Boolean {
            if (librariesLoaded) return true
            return try {
                // Must load the Rust core library before the JNI wrapper that links against it.
                System.loadLibrary("skydiving_telemetry")
                System.loadLibrary("telemetry_jni")
                librariesLoaded = true
                libraryLoadError = null
                Log.i(TAG, "Loaded skydiving_telemetry and telemetry_jni successfully")
                true
            } catch (t: Throwable) {
                val msg = "Failed to load native libraries: ${t::class.java.simpleName}: ${t.message}"
                libraryLoadError = msg
                Log.e(TAG, msg, t)
                false
            }
        }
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

    private val sensorManager: SensorManager? =
        context.applicationContext.getSystemService(Context.SENSOR_SERVICE) as? SensorManager
    private val barometer: Sensor? = sensorManager?.getDefaultSensor(Sensor.TYPE_PRESSURE)
    private val accelerometer: Sensor? = sensorManager?.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val gyroscope: Sensor? = sensorManager?.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

    private var handle: Long = 0L
    private var lastPressureHpa = 1013.25f
    private var lastGyro = floatArrayOf(0f, 0f, 0f)
    private var activeAccelPeriodUs = ACCEL_PERIOD_NOMINAL_US
    private var isRunning = false

    var lastError: String? = null
        private set

    val isNativeReady: Boolean get() = handle != 0L
    val hasSensorService: Boolean get() = sensorManager != null
    val hasBarometer: Boolean get() = barometer != null
    val hasAccelerometer: Boolean get() = accelerometer != null
    val hasGyroscope: Boolean get() = gyroscope != null

    init {
        if (ensureLibrariesLoaded()) {
            handle = try {
                val h = nativeNew()
                if (h == 0L) {
                    lastError = "nativeNew() returned null handle (0)"
                    Log.e(TAG, lastError!!)
                }
                h
            } catch (t: Throwable) {
                lastError = "nativeNew() failed: ${t::class.java.simpleName}: ${t.message}"
                Log.e(TAG, lastError!!, t)
                0L
            }
        } else {
            lastError = libraryLoadError
        }
    }

    fun start(): Boolean {
        if (isRunning) return true
        val sm = sensorManager
        if (sm == null) {
            lastError = "SensorManager service unavailable on this device"
            Log.e(TAG, lastError!!)
            return false
        }
        if (handle == 0L) {
            lastError = lastError ?: libraryLoadError ?: "Native engine not initialized"
            Log.e(TAG, lastError!!)
            return false
        }

        return try {
            isRunning = true
            activeAccelPeriodUs = ACCEL_PERIOD_NOMINAL_US
            barometer?.let { sm.registerListener(this, it, 20_000) } // 50 Hz
            accelerometer?.let { sm.registerListener(this, it, activeAccelPeriodUs) } // 100 Hz
            gyroscope?.let { sm.registerListener(this, it, 10_000) } // 100 Hz
            true
        } catch (t: Throwable) {
            isRunning = false
            lastError = "Failed to register sensor listeners: ${t::class.java.simpleName}: ${t.message}"
            Log.e(TAG, lastError!!, t)
            false
        }
    }

    fun stop() {
        if (!isRunning) return
        isRunning = false
        try {
            sensorManager?.unregisterListener(this)
        } catch (t: Throwable) {
            Log.e(TAG, "Error unregistering sensor listener", t)
        }
    }

    fun reset() {
        lastPressureHpa = 1013.25f
        lastGyro[0] = 0f
        lastGyro[1] = 0f
        lastGyro[2] = 0f
        if (handle != 0L) {
            try {
                nativeReset(handle)
            } catch (t: Throwable) {
                lastError = "nativeReset() failed: ${t::class.java.simpleName}: ${t.message}"
                Log.e(TAG, lastError!!, t)
            }
        }
    }

    fun close() {
        stop()
        if (handle != 0L) {
            val toFree = handle
            handle = 0L
            try {
                nativeFree(toFree)
            } catch (t: Throwable) {
                Log.e(TAG, "nativeFree() failed", t)
            }
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (!isRunning || handle == 0L) return

        try {
            when (event.sensor.type) {
                Sensor.TYPE_PRESSURE -> {
                    if (event.values.isNotEmpty()) {
                        lastPressureHpa = event.values[0]
                    }
                }
                Sensor.TYPE_GYROSCOPE -> {
                    if (event.values.size >= 3) {
                        lastGyro[0] = event.values[0] * RAD_TO_DEG
                        lastGyro[1] = event.values[1] * RAD_TO_DEG
                        lastGyro[2] = event.values[2] * RAD_TO_DEG
                    }
                }
                Sensor.TYPE_ACCELEROMETER -> {
                    if (event.values.size < 3) return
                    val tsMs = SystemClock.elapsedRealtime()
                    val ax = event.values[0] / GRAVITY_MPS2
                    val ay = event.values[1] / GRAVITY_MPS2
                    val az = event.values[2] / GRAVITY_MPS2

                    val fused = nativePushSample(
                        handle, tsMs, lastPressureHpa,
                        ax, ay, az,
                        lastGyro[0], lastGyro[1], lastGyro[2]
                    ) ?: return

                    if (fused.size < 7) return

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
                        val sm = sensorManager
                        val accel = accelerometer
                        if (sm != null && accel != null) {
                            sm.unregisterListener(this, accel)
                            sm.registerListener(this, accel, activeAccelPeriodUs)
                        }
                    }

                    onTelemetry(sample)
                }
            }
        } catch (t: Throwable) {
            lastError = "Sensor callback error: ${t::class.java.simpleName}: ${t.message}"
            Log.e(TAG, lastError!!, t)
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
}
