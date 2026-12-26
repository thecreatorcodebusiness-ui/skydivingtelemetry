mod android_sensors;
mod fusion;
mod processor;
mod sensors;

use android_sensors::*;
use fusion::*;
use processor::TelemetryProcessor;
use sensors::{accelerometer, barometer, gyroscope};

fn main() {
    let mut manager = AndroidSensorManager::default();
    let mut processor = TelemetryProcessor::default();
    let mut fusion = SensorFusion::new(0.8);

    // Simulated jump timeline: Ground -> Climb -> Freefall -> CanopyOpening -> UnderCanopy -> Landed
    let timeline = [
        (
            "Ground",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 0,
                    pressure_hpa: 1013.25,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 0,
                    x_g: 0.02,
                    y_g: -0.01,
                    z_g: 1.00,
                },
                AndroidSensorEvent::Gyroscope {
                    timestamp_ms: 0,
                    x_dps: 0.2,
                    y_dps: -0.1,
                    z_dps: 0.1,
                },
            ],
        ),
        (
            "Climb",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 1_000,
                    pressure_hpa: 1012.40,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 1_000,
                    x_g: 0.05,
                    y_g: 0.00,
                    z_g: 1.15,
                },
            ],
        ),
        (
            "Freefall",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 2_000,
                    pressure_hpa: 1020.00,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 2_000,
                    x_g: 0.10,
                    y_g: -0.05,
                    z_g: 0.95,
                },
                AndroidSensorEvent::Gyroscope {
                    timestamp_ms: 2_000,
                    x_dps: 12.0,
                    y_dps: -4.0,
                    z_dps: 3.5,
                },
            ],
        ),
        (
            "Opening shock",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 3_000,
                    pressure_hpa: 1025.00,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 3_000,
                    x_g: 0.25,
                    y_g: 0.15,
                    z_g: 5.20,
                },
            ],
        ),
        (
            "Under canopy",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 4_000,
                    pressure_hpa: 1026.00,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 4_000,
                    x_g: 0.04,
                    y_g: 0.02,
                    z_g: 1.05,
                },
            ],
        ),
        (
            "Landed",
            vec![
                AndroidSensorEvent::Barometer {
                    timestamp_ms: 5_000,
                    pressure_hpa: 1026.00,
                },
                AndroidSensorEvent::Accelerometer {
                    timestamp_ms: 5_000,
                    x_g: 0.00,
                    y_g: 0.00,
                    z_g: 1.00,
                },
            ],
        ),
    ];

    println!("=== skydiving_telemetry sensor fusion run ===");
    println!(
        "Configured ranges: baro={}..={} Hz (active {} Hz) | accel={}..={} Hz (shock up to {} Hz @ {:.1}g) | gyro={}..={} Hz (active {} Hz)",
        barometer::TARGET_SAMPLE_RATE_HZ_MIN,
        barometer::TARGET_SAMPLE_RATE_HZ_MAX,
        manager.baro_rate_hz(),
        accelerometer::TARGET_SAMPLE_RATE_HZ_MIN,
        accelerometer::TARGET_SAMPLE_RATE_HZ_MAX,
        accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX,
        accelerometer::DEFAULT_SHOCK_THRESHOLD_G,
        gyroscope::TARGET_SAMPLE_RATE_HZ_MIN,
        gyroscope::TARGET_SAMPLE_RATE_HZ_MAX,
        manager.gyro_rate_hz(),
    );

    for (label, events) in &timeline {
        if let Some(packet) = manager.process_events(&mut processor, events) {
            let fused = fusion.update(&packet);
            println!(
                "[{label:13}] t={:4}ms | state={:?} | alt={:.1}m | vspeed={:+.2} m/s | |a|={:.2}g | |w|={:.2} deg/s | shock={} (accel_rate={}Hz)",
                fused.timestamp_ms,
                fused.flight_state,
                fused.altitude_m.unwrap_or(0.0),
                fused.vertical_speed_mps,
                fused.accel_magnitude_g.unwrap_or(0.0),
                fused.gyro_magnitude_dps.unwrap_or(0.0),
                fused.shock_detected,
                manager.accel_rate_hz(),
            );
        }
    }
}
