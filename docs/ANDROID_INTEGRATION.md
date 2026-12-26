# Android Integration Guide (JNI + `SensorManager`)

`skydiving_telemetry` builds both a Rust library (`lib`) and a C-ABI shared library (`cdylib`, `libskydiving_telemetry.so`) exposing four minimal FFI functions:

- `telemetry_new()` — allocates an opaque `TelemetryEngine*`
- `telemetry_push_sample(engine, timestamp_ms, pressure_hpa, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, out)` — returns `0` on success, `-1` on null pointers
- `telemetry_reset(engine)` — resets rolling filters, fusion history, and active sensor rates
- `telemetry_free(engine)` — frees the engine handle

## 1. Build for Android ABIs

Install `cargo-ndk` and the Android Rust targets, then build `.so` libraries directly into your Android app's `jniLibs/`:

```bash
rustup target add aarch64-linux-android armv7-linux-androideabi x86_64-linux-android
cargo install cargo-ndk
cargo ndk -t arm64-v8a -t armeabi-v7a -t x86_64 -o app/src/main/jniLibs build --release
```

## 2. C/C++ JNI Wrapper (`telemetry_jni.c`)

```c
#include <jni.h>
#include <stdint.h>

typedef struct TelemetryEngine TelemetryEngine;

typedef struct {
    uint64_t timestamp_ms;
    float altitude_m;
    float vertical_speed_mps;
    float accel_magnitude_g;
    float gyro_magnitude_dps;
    uint8_t flight_state;              // 0=Ground, 1=Climb, 2=Freefall, 3=CanopyOpening, 4=UnderCanopy, 5=Landed
    uint8_t shock_detected;            // 0 or 1
    uint16_t recommended_accel_rate_hz; // 100 Hz nominal, 200 Hz during shock
} CFusedTelemetry;

extern TelemetryEngine* telemetry_new(void);
extern int32_t telemetry_push_sample(
    TelemetryEngine* engine,
    uint64_t timestamp_ms,
    float pressure_hpa,
    float accel_x, float accel_y, float accel_z,
    float gyro_x, float gyro_y, float gyro_z,
    CFusedTelemetry* out);
extern void telemetry_reset(TelemetryEngine* engine);
extern void telemetry_free(TelemetryEngine* engine);

JNIEXPORT jlong JNICALL
Java_com_example_skydiving_TelemetryBridge_nativeNew(JNIEnv* env, jobject thiz) {
    (void)env; (void)thiz;
    return (jlong)(uintptr_t)telemetry_new();
}

JNIEXPORT jfloatArray JNICALL
Java_com_example_skydiving_TelemetryBridge_nativePushSample(
    JNIEnv* env, jobject thiz, jlong handle,
    jlong timestamp_ms, jfloat pressure_hpa,
    jfloat ax, jfloat ay, jfloat az,
    jfloat gx, jfloat gy, jfloat gz) {
    (void)thiz;
    CFusedTelemetry out;
    if (telemetry_push_sample((TelemetryEngine*)(uintptr_t)handle, (uint64_t)timestamp_ms,
                              pressure_hpa, ax, ay, az, gx, gy, gz, &out) != 0) {
        return NULL;
    }

    jfloat values[7] = {
        out.altitude_m,
        out.vertical_speed_mps,
        out.accel_magnitude_g,
        out.gyro_magnitude_dps,
        (jfloat)out.flight_state,
        (jfloat)out.shock_detected,
        (jfloat)out.recommended_accel_rate_hz,
    };
    jfloatArray result = (*env)->NewFloatArray(env, 7);
    if (result != NULL) {
        (*env)->SetFloatArrayRegion(env, result, 0, 7, values);
    }
    return result;
}

JNIEXPORT void JNICALL
Java_com_example_skydiving_TelemetryBridge_nativeReset(JNIEnv* env, jobject thiz, jlong handle) {
    (void)env; (void)thiz;
    telemetry_reset((TelemetryEngine*)(uintptr_t)handle);
}

JNIEXPORT void JNICALL
Java_com_example_skydiving_TelemetryBridge_nativeFree(JNIEnv* env, jobject thiz, jlong handle) {
    (void)env; (void)thiz;
    telemetry_free((TelemetryEngine*)(uintptr_t)handle);
}
```

## 3. Kotlin `SensorManager` Setup (`TelemetryBridge.kt`)

```kotlin
package com.example.skydiving

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.SystemClock

class TelemetryBridge(context: Context) : SensorEventListener {
    companion object {
        init {
            System.loadLibrary("skydiving_telemetry")
            System.loadLibrary("telemetry_jni")
        }

        private const val GRAVITY_MPS2 = 9.80665f
        private const val RAD_TO_DEG = 57.2957795f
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
    private var activeAccelPeriodUs = 10_000 // 100 Hz nominal (5,000 us = 200 Hz shock mode)

    fun start() {
        barometer?.let { sensorManager.registerListener(this, it, 20_000) }       // 50 Hz
        accelerometer?.let { sensorManager.registerListener(this, it, activeAccelPeriodUs) } // 100 Hz
        gyroscope?.let { sensorManager.registerListener(this, it, 10_000) }       // 100 Hz
    }

    fun stop() {
        sensorManager.unregisterListener(this)
    }

    fun reset() {
        nativeReset(handle)
    }

    fun close() {
        stop()
        if (handle != 0L) {
            nativeFree(handle)
            handle = 0L
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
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

                val recommendedHz = fused[6].toInt()
                val targetPeriodUs = if (recommendedHz >= 200) 5_000 else 10_000
                if (targetPeriodUs != activeAccelPeriodUs) {
                    activeAccelPeriodUs = targetPeriodUs
                    accelerometer?.let {
                        sensorManager.unregisterListener(this, it)
                        sensorManager.registerListener(this, it, activeAccelPeriodUs)
                    }
                }
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
}
```
