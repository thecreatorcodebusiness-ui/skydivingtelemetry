//! Core telemetry library and C-ABI / FFI interface for Android JNI integration.

pub mod android_sensors;
pub mod csv_loader;
pub mod fusion;
pub mod processor;
pub mod sensors;

use android_sensors::{AndroidSensorEvent, AndroidSensorManager};
use fusion::{FlightState, SensorFusion};
use processor::TelemetryProcessor;

/// Opaque engine handle wrapping the sensor manager, filter pipeline, and fusion estimator.
pub struct TelemetryEngine {
    manager: AndroidSensorManager,
    processor: TelemetryProcessor,
    fusion: SensorFusion,
}

impl Default for TelemetryEngine {
    fn default() -> Self {
        Self {
            manager: AndroidSensorManager::default(),
            processor: TelemetryProcessor::default(),
            fusion: SensorFusion::new(0.8),
        }
    }
}

/// C-ABI representation of a fused telemetry snapshot returned to native/JNI callers.
///
/// `flight_state` numeric codes:
/// - `0`: `Ground`
/// - `1`: `Climb`
/// - `2`: `Freefall`
/// - `3`: `CanopyOpening`
/// - `4`: `UnderCanopy`
/// - `5`: `Landed`
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CFusedTelemetry {
    pub timestamp_ms: u64,
    pub altitude_m: f32,
    pub vertical_speed_mps: f32,
    pub accel_magnitude_g: f32,
    pub gyro_magnitude_dps: f32,
    pub flight_state: u8,
    pub shock_detected: u8,
    pub recommended_accel_rate_hz: u16,
}

fn flight_state_code(state: FlightState) -> u8 {
    match state {
        FlightState::Ground => 0,
        FlightState::Climb => 1,
        FlightState::Freefall => 2,
        FlightState::CanopyOpening => 3,
        FlightState::UnderCanopy => 4,
        FlightState::Landed => 5,
    }
}

/// Allocates a new [`TelemetryEngine`] on the heap.
///
/// The caller owns the returned pointer and must release it with [`telemetry_free`].
#[unsafe(no_mangle)]
pub extern "C" fn telemetry_new() -> *mut TelemetryEngine {
    Box::into_raw(Box::new(TelemetryEngine::default()))
}

/// Processes a single synchronized sensor sample (barometer, accelerometer, gyroscope)
/// and writes the resulting fused snapshot to `out`.
///
/// Returns `0` on success, or `-1` if `engine` or `out` is null.
///
/// # Safety
/// - `engine` must be null or a valid pointer returned by [`telemetry_new`].
/// - `out` must be null or point to writable memory aligned for [`CFusedTelemetry`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn telemetry_push_sample(
    engine: *mut TelemetryEngine,
    timestamp_ms: u64,
    pressure_hpa: f32,
    accel_x: f32,
    accel_y: f32,
    accel_z: f32,
    gyro_x: f32,
    gyro_y: f32,
    gyro_z: f32,
    out: *mut CFusedTelemetry,
) -> i32 {
    if engine.is_null() || out.is_null() {
        return -1;
    }

    let engine = unsafe { &mut *engine };
    let events = [
        AndroidSensorEvent::Barometer {
            timestamp_ms,
            pressure_hpa,
        },
        AndroidSensorEvent::Accelerometer {
            timestamp_ms,
            x_g: accel_x,
            y_g: accel_y,
            z_g: accel_z,
        },
        AndroidSensorEvent::Gyroscope {
            timestamp_ms,
            x_dps: gyro_x,
            y_dps: gyro_y,
            z_dps: gyro_z,
        },
    ];

    let Some(packet) = engine
        .manager
        .process_events(&mut engine.processor, &events)
    else {
        return -1;
    };

    let fused = engine.fusion.update(&packet);
    let result = CFusedTelemetry {
        timestamp_ms: fused.timestamp_ms,
        altitude_m: fused.altitude_m.unwrap_or(0.0),
        vertical_speed_mps: fused.vertical_speed_mps,
        accel_magnitude_g: fused.accel_magnitude_g.unwrap_or(0.0),
        gyro_magnitude_dps: fused.gyro_magnitude_dps.unwrap_or(0.0),
        flight_state: flight_state_code(fused.flight_state),
        shock_detected: u8::from(fused.shock_detected),
        recommended_accel_rate_hz: engine.manager.accel_rate_hz(),
    };

    unsafe {
        out.write(result);
    }
    0
}

/// Resets the internal filter windows and fusion state of `engine`.
///
/// Does nothing if `engine` is null.
///
/// # Safety
/// - `engine` must be null or a valid pointer returned by [`telemetry_new`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn telemetry_reset(engine: *mut TelemetryEngine) {
    if engine.is_null() {
        return;
    }
    let engine = unsafe { &mut *engine };
    engine.processor.reset();
    engine.fusion.reset();
    engine.manager = AndroidSensorManager::default();
}

/// Releases a [`TelemetryEngine`] previously allocated by [`telemetry_new`].
///
/// Does nothing if `engine` is null.
///
/// # Safety
/// - `engine` must be null or a valid pointer returned by [`telemetry_new`] and not yet freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn telemetry_free(engine: *mut TelemetryEngine) {
    if engine.is_null() {
        return;
    }
    unsafe {
        drop(Box::from_raw(engine));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::MaybeUninit;

    #[test]
    fn ffi_lifecycle_processes_sample_and_resets() {
        let engine = telemetry_new();
        assert!(!engine.is_null());

        let mut out = MaybeUninit::<CFusedTelemetry>::uninit();
        let status = unsafe {
            telemetry_push_sample(
                engine,
                1_000,
                1013.25,
                0.0,
                0.0,
                1.0,
                0.1,
                -0.1,
                0.0,
                out.as_mut_ptr(),
            )
        };
        assert_eq!(status, 0);

        let sample = unsafe { out.assume_init() };
        assert_eq!(sample.timestamp_ms, 1_000);
        assert_eq!(sample.flight_state, 0); // Ground
        assert_eq!(sample.shock_detected, 0);
        assert_eq!(sample.recommended_accel_rate_hz, 100);
        assert!(sample.altitude_m.abs() < 0.01);

        // Shock event should flag shock_detected and boost recommended_accel_rate_hz to 200 Hz.
        let status = unsafe {
            telemetry_push_sample(
                engine,
                1_010,
                1013.25,
                0.0,
                0.0,
                5.5,
                0.0,
                0.0,
                0.0,
                out.as_mut_ptr(),
            )
        };
        assert_eq!(status, 0);
        let shock_sample = unsafe { out.assume_init() };
        assert_eq!(shock_sample.shock_detected, 1);
        assert_eq!(shock_sample.recommended_accel_rate_hz, 200);

        unsafe {
            telemetry_reset(engine);
            telemetry_free(engine);
        }
    }

    #[test]
    fn ffi_handles_null_pointers_safely() {
        let mut out = MaybeUninit::<CFusedTelemetry>::uninit();
        assert_eq!(
            unsafe {
                telemetry_push_sample(
                    std::ptr::null_mut(),
                    0,
                    1013.25,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                    0.0,
                    0.0,
                    out.as_mut_ptr(),
                )
            },
            -1
        );

        let engine = telemetry_new();
        assert_eq!(
            unsafe {
                telemetry_push_sample(
                    engine,
                    0,
                    1013.25,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                    0.0,
                    0.0,
                    std::ptr::null_mut(),
                )
            },
            -1
        );

        unsafe {
            telemetry_reset(std::ptr::null_mut());
            telemetry_free(std::ptr::null_mut());
            telemetry_free(engine);
        }
    }
}
