#include <jni.h>
#include <stdint.h>

typedef struct TelemetryEngine TelemetryEngine;

typedef struct {
    uint64_t timestamp_ms;
    float altitude_m;
    float vertical_speed_mps;
    float accel_magnitude_g;
    float gyro_magnitude_dps;
    uint8_t flight_state;               // 0=Ground, 1=Climb, 2=Freefall, 3=CanopyOpening, 4=UnderCanopy, 5=Landed
    uint8_t shock_detected;             // 0 or 1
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
    (void)env;
    (void)thiz;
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
    (void)env;
    (void)thiz;
    telemetry_reset((TelemetryEngine*)(uintptr_t)handle);
}

JNIEXPORT void JNICALL
Java_com_example_skydiving_TelemetryBridge_nativeFree(JNIEnv* env, jobject thiz, jlong handle) {
    (void)env;
    (void)thiz;
    telemetry_free((TelemetryEngine*)(uintptr_t)handle);
}
