use std::env;
use std::path::Path;
use std::process;

use skydiving_telemetry::android_sensors::*;
use skydiving_telemetry::csv_loader::{load_csv_events, replay_rows, CSV_HEADER};
use skydiving_telemetry::fusion::*;
use skydiving_telemetry::processor::TelemetryProcessor;
use skydiving_telemetry::sensors::{accelerometer, barometer, gyroscope};

/// Inverse of [`barometer::BarometerReading::from_pressure`] for generating simulated pressure data.
fn pressure_from_altitude_m(altitude_m: f32) -> f32 {
    barometer::SEA_LEVEL_PRESSURE_HPA * (1.0 - altitude_m / 44_330.0).powf(1.0 / 0.1903)
}

fn push_tick(
    manager: &mut AndroidSensorManager,
    processor: &mut TelemetryProcessor,
    fusion: &mut SensorFusion,
    timestamp_ms: u64,
    altitude_m: f32,
    accel: (f32, f32, f32),
    gyro: (f32, f32, f32),
) -> Option<FusedTelemetry> {
    let events = [
        AndroidSensorEvent::Barometer {
            timestamp_ms,
            pressure_hpa: pressure_from_altitude_m(altitude_m),
        },
        AndroidSensorEvent::Accelerometer {
            timestamp_ms,
            x_g: accel.0,
            y_g: accel.1,
            z_g: accel.2,
        },
        AndroidSensorEvent::Gyroscope {
            timestamp_ms,
            x_dps: gyro.0,
            y_dps: gyro.1,
            z_dps: gyro.2,
        },
    ];
    manager
        .process_events(processor, &events)
        .map(|packet| fusion.update(&packet))
}

fn print_snapshot(label: &str, fused: &FusedTelemetry, accel_rate_hz: u16) {
    println!(
        "[{label:13}] t={:4}s | state={:?} | alt={:6.1}m | vspeed={:+6.2} m/s | |a|={:.2}g | |w|={:.2} deg/s | shock={} (accel_rate={}Hz)",
        fused.timestamp_ms / 1_000,
        fused.flight_state,
        fused.altitude_m.unwrap_or(0.0),
        fused.vertical_speed_mps,
        fused.accel_magnitude_g.unwrap_or(0.0),
        fused.gyro_magnitude_dps.unwrap_or(0.0),
        fused.shock_detected,
        accel_rate_hz,
    );
}

fn print_usage(program: &str) {
    println!("Usage: {program} [--csv <path>]");
    println!("  (no args)        Run the built-in simulated jump timeline");
    println!("  --csv <path>     Process telemetry CSV ({CSV_HEADER})");
    println!("  -h, --help       Show this help message");
}

fn run_csv_mode(path: &Path) -> Result<(), String> {
    let rows = load_csv_events(path)?;
    let summary = replay_rows(&rows);

    println!("=== skydiving_telemetry CSV replay: {} ===", path.display());
    println!("Samples processed: {}", summary.samples);
    println!("Duration:          {:.2} s", summary.duration_ms() as f32 / 1_000.0);

    println!("\n--- State transitions ({}) ---", summary.transitions.len());
    if summary.transitions.is_empty() {
        println!("(none)");
    } else {
        for tr in &summary.transitions {
            println!(
                "  t={:7.2}s | {:?} -> {:?}",
                tr.timestamp_ms as f32 / 1_000.0,
                tr.from,
                tr.to
            );
        }
    }

    println!("\n--- Summary stats ---");
    println!(
        "  Altitude range:  {:.1} m .. {:.1} m",
        summary.min_altitude_m, summary.max_altitude_m
    );
    println!("  Max climb rate:  {:+.2} m/s", summary.max_climb_mps);
    println!("  Max descent:     {:+.2} m/s", summary.max_descent_mps);
    println!("  Peak |accel|:    {:.2} g", summary.peak_accel_g);
    println!("  Peak |gyro|:     {:.2} deg/s", summary.peak_gyro_dps);
    println!("  Shock events:    {}", summary.shock_events);
    if let Some(final_state) = summary.final_state {
        println!("  Final state:     {final_state:?}");
    }

    Ok(())
}

fn run_simulation() {
    let mut manager = AndroidSensorManager::default();
    let mut processor = TelemetryProcessor::default();
    let mut fusion = SensorFusion::new(0.8);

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

    let mut t_s: u64 = 0;
    let mut alt_m: f32 = 0.0;
    let mut last = None;

    // 1. Ground: steady at 0 m for 10 s.
    for _ in 0..10 {
        last = push_tick(
            &mut manager,
            &mut processor,
            &mut fusion,
            t_s * 1_000,
            alt_m,
            (0.02, -0.01, 1.00),
            (0.2, -0.1, 0.1),
        );
        t_s += 1;
    }
    if let Some(f) = last {
        print_snapshot("Ground", &f, manager.accel_rate_hz());
    }

    // 2. Climb: ascend at +10 m/s to 2,000 m.
    for _ in 0..200 {
        alt_m += 10.0;
        last = push_tick(
            &mut manager,
            &mut processor,
            &mut fusion,
            t_s * 1_000,
            alt_m,
            (0.05, 0.00, 1.15),
            (0.3, 0.1, -0.2),
        );
        t_s += 1;
    }
    if let Some(f) = last {
        print_snapshot("Climb", &f, manager.accel_rate_hz());
    }

    // 3. Freefall: descend at -50 m/s for 20 s.
    for _ in 0..20 {
        alt_m -= 50.0;
        last = push_tick(
            &mut manager,
            &mut processor,
            &mut fusion,
            t_s * 1_000,
            alt_m,
            (0.10, -0.05, 0.95),
            (12.0, -4.0, 3.5),
        );
        t_s += 1;
    }
    if let Some(f) = last {
        print_snapshot("Freefall", &f, manager.accel_rate_hz());
    }

    // 4. CanopyOpening: high-G opening shock while still descending quickly.
    alt_m -= 35.0;
    last = push_tick(
        &mut manager,
        &mut processor,
        &mut fusion,
        t_s * 1_000,
        alt_m,
        (0.25, 0.15, 5.20),
        (18.0, -6.0, 5.0),
    );
    t_s += 1;
    if let Some(f) = last {
        print_snapshot("Opening shock", &f, manager.accel_rate_hz());
    }

    // 5. UnderCanopy: stabilized descent at -5 m/s down to ground level.
    while alt_m > 0.0 {
        alt_m = (alt_m - 5.0).max(0.0);
        last = push_tick(
            &mut manager,
            &mut processor,
            &mut fusion,
            t_s * 1_000,
            alt_m,
            (0.04, 0.02, 1.05),
            (1.2, -0.4, 0.3),
        );
        t_s += 1;
    }
    if let Some(f) = last {
        print_snapshot("Under canopy", &f, manager.accel_rate_hz());
    }

    // 6. Landed: stationary at 0 m long enough for rolling/LPF filters to settle.
    for _ in 0..30 {
        last = push_tick(
            &mut manager,
            &mut processor,
            &mut fusion,
            t_s * 1_000,
            0.0,
            (0.00, 0.00, 1.00),
            (0.0, 0.0, 0.0),
        );
        t_s += 1;
    }
    if let Some(f) = last {
        print_snapshot("Landed", &f, manager.accel_rate_hz());
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let program = args
        .first()
        .map(String::as_str)
        .unwrap_or("skydiving_telemetry");

    match args.get(1).map(String::as_str) {
        None => run_simulation(),
        Some("-h" | "--help") => print_usage(program),
        Some("--csv") => {
            let Some(path) = args.get(2) else {
                eprintln!("Error: --csv requires a file path.");
                print_usage(program);
                process::exit(1);
            };
            if let Err(err) = run_csv_mode(Path::new(path)) {
                eprintln!("Error: {err}");
                process::exit(1);
            }
        }
        Some(flag) if flag.starts_with("--csv=") => {
            let path = &flag["--csv=".len()..];
            if path.is_empty() {
                eprintln!("Error: --csv= requires a non-empty file path.");
                print_usage(program);
                process::exit(1);
            }
            if let Err(err) = run_csv_mode(Path::new(path)) {
                eprintln!("Error: {err}");
                process::exit(1);
            }
        }
        Some(other) => {
            eprintln!("Error: unrecognized argument '{other}'.");
            print_usage(program);
            process::exit(1);
        }
    }
}
