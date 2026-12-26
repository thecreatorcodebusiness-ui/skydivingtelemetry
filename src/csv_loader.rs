//! CSV telemetry loader and replay summary utilities.

use std::fs;
use std::path::Path;

use crate::android_sensors::{AndroidSensorEvent, AndroidSensorManager};
use crate::fusion::{FlightState, FusedTelemetry, SensorFusion};
use crate::processor::TelemetryProcessor;

/// Expected CSV column order.
pub const CSV_HEADER: &str = "timestamp_ms,pressure_hpa,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z";

/// A single timestamped transition between two [`FlightState`] values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateTransition {
    pub timestamp_ms: u64,
    pub from: FlightState,
    pub to: FlightState,
}

/// Summary statistics computed across a replayed telemetry stream.
#[derive(Debug, Clone, PartialEq)]
pub struct JumpSummary {
    pub samples: usize,
    pub start_timestamp_ms: Option<u64>,
    pub end_timestamp_ms: Option<u64>,
    pub min_altitude_m: f32,
    pub max_altitude_m: f32,
    pub max_climb_mps: f32,
    pub max_descent_mps: f32,
    pub peak_accel_g: f32,
    pub peak_gyro_dps: f32,
    pub shock_events: usize,
    pub final_state: Option<FlightState>,
    pub transitions: Vec<StateTransition>,
}

impl JumpSummary {
    /// Total duration between the first and last processed samples, in milliseconds.
    pub fn duration_ms(&self) -> u64 {
        match (self.start_timestamp_ms, self.end_timestamp_ms) {
            (Some(start), Some(end)) => end.saturating_sub(start),
            _ => 0,
        }
    }
}

/// Reads and parses telemetry rows from a CSV file at `path`.
pub fn load_csv_events(path: &Path) -> Result<Vec<[AndroidSensorEvent; 3]>, String> {
    let contents =
        fs::read_to_string(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    parse_csv_str(&contents)
}

/// Parses CSV content with columns:
/// `timestamp_ms,pressure_hpa,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z`.
pub fn parse_csv_str(contents: &str) -> Result<Vec<[AndroidSensorEvent; 3]>, String> {
    let mut rows = Vec::new();
    let mut header_checked = false;

    for (idx, raw_line) in contents.lines().enumerate() {
        let line_num = idx + 1;
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }

        if !header_checked {
            header_checked = true;
            if line.starts_with("timestamp_ms") {
                continue;
            }
        }

        rows.push(parse_csv_line(line, line_num)?);
    }

    Ok(rows)
}

fn parse_csv_line(line: &str, line_num: usize) -> Result<[AndroidSensorEvent; 3], String> {
    let fields: Vec<&str> = line.split(',').map(str::trim).collect();
    if fields.len() != 8 {
        return Err(format!(
            "line {line_num}: expected 8 columns ({CSV_HEADER}), found {}",
            fields.len()
        ));
    }

    let timestamp_ms = fields[0]
        .parse::<u64>()
        .map_err(|e| format!("line {line_num}: invalid timestamp_ms '{}': {e}", fields[0]))?;
    let pressure_hpa = parse_f32(fields[1], line_num, "pressure_hpa")?;
    let accel_x = parse_f32(fields[2], line_num, "accel_x")?;
    let accel_y = parse_f32(fields[3], line_num, "accel_y")?;
    let accel_z = parse_f32(fields[4], line_num, "accel_z")?;
    let gyro_x = parse_f32(fields[5], line_num, "gyro_x")?;
    let gyro_y = parse_f32(fields[6], line_num, "gyro_y")?;
    let gyro_z = parse_f32(fields[7], line_num, "gyro_z")?;

    Ok([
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
    ])
}

fn parse_f32(field: &str, line_num: usize, name: &str) -> Result<f32, String> {
    field
        .parse::<f32>()
        .map_err(|e| format!("line {line_num}: invalid {name} '{field}': {e}"))
}

/// Processes parsed CSV rows through `AndroidSensorManager`, `TelemetryProcessor`, and `SensorFusion`,
/// returning recorded state transitions and summary statistics.
pub fn replay_rows(rows: &[[AndroidSensorEvent; 3]]) -> JumpSummary {
    let mut manager = AndroidSensorManager::default();
    let mut processor = TelemetryProcessor::default();
    let mut fusion = SensorFusion::new(0.8);

    let mut summary = JumpSummary {
        samples: 0,
        start_timestamp_ms: None,
        end_timestamp_ms: None,
        min_altitude_m: f32::INFINITY,
        max_altitude_m: f32::NEG_INFINITY,
        max_climb_mps: f32::NEG_INFINITY,
        max_descent_mps: f32::INFINITY,
        peak_accel_g: 0.0,
        peak_gyro_dps: 0.0,
        shock_events: 0,
        final_state: None,
        transitions: Vec::new(),
    };

    let mut prev_state: Option<FlightState> = None;

    for events in rows {
        if let Some(packet) = manager.process_events(&mut processor, events) {
            let fused: FusedTelemetry = fusion.update(&packet);
            summary.samples += 1;
            if summary.start_timestamp_ms.is_none() {
                summary.start_timestamp_ms = Some(fused.timestamp_ms);
            }
            summary.end_timestamp_ms = Some(fused.timestamp_ms);

            if let Some(alt) = fused.altitude_m {
                summary.min_altitude_m = summary.min_altitude_m.min(alt);
                summary.max_altitude_m = summary.max_altitude_m.max(alt);
            }
            summary.max_climb_mps = summary.max_climb_mps.max(fused.vertical_speed_mps);
            summary.max_descent_mps = summary.max_descent_mps.min(fused.vertical_speed_mps);

            if let Some(accel_mag) = fused.accel_magnitude_g {
                summary.peak_accel_g = summary.peak_accel_g.max(accel_mag);
            }
            if let Some(gyro_mag) = fused.gyro_magnitude_dps {
                summary.peak_gyro_dps = summary.peak_gyro_dps.max(gyro_mag);
            }
            if fused.shock_detected {
                summary.shock_events += 1;
            }

            if let Some(from) = prev_state {
                if fused.flight_state != from {
                    summary.transitions.push(StateTransition {
                        timestamp_ms: fused.timestamp_ms,
                        from,
                        to: fused.flight_state,
                    });
                }
            }
            prev_state = Some(fused.flight_state);
            summary.final_state = Some(fused.flight_state);
        }
    }

    if summary.samples == 0 {
        summary.min_altitude_m = 0.0;
        summary.max_altitude_m = 0.0;
        summary.max_climb_mps = 0.0;
        summary.max_descent_mps = 0.0;
    }

    summary
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_csv_with_header_comments_and_blank_lines() {
        let csv = "\
# Sample telemetry
timestamp_ms,pressure_hpa,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z

0, 1013.25, 0.0, 0.0, 1.0, 0.1, -0.1, 0.0
1000, 1012.00, 0.05, 0.0, 1.1, 0.2, 0.0, 0.1
";
        let rows = parse_csv_str(csv).expect("valid CSV should parse");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0][0].timestamp_ms(), 0);
        assert_eq!(rows[1][0].timestamp_ms(), 1_000);
    }

    #[test]
    fn rejects_invalid_column_count_and_numbers() {
        let bad_cols = "0,1013.25,0.0,0.0,1.0";
        assert!(parse_csv_str(bad_cols).is_err());

        let bad_num = "0,not_a_number,0.0,0.0,1.0,0.0,0.0,0.0";
        assert!(parse_csv_str(bad_num).is_err());
    }

    #[test]
    fn replay_rows_records_transitions_and_summary() {
        let mut csv = String::from(CSV_HEADER);
        csv.push('\n');

        let pressure = |alt_m: f32| {
            crate::sensors::barometer::SEA_LEVEL_PRESSURE_HPA
                * (1.0 - alt_m / 44_330.0).powf(1.0 / 0.1903)
        };

        let mut t = 0u64;
        for _ in 0..5 {
            csv.push_str(&format!("{t},{:.2},0,0,1.0,0,0,0\n", pressure(0.0)));
            t += 1_000;
        }
        let mut alt = 0.0f32;
        for _ in 0..40 {
            alt += 10.0;
            csv.push_str(&format!("{t},{:.2},0,0,1.15,0,0,0\n", pressure(alt)));
            t += 1_000;
        }
        for _ in 0..10 {
            alt -= 50.0;
            csv.push_str(&format!("{t},{:.2},0,0,0.95,10,0,0\n", pressure(alt.max(0.0))));
            t += 1_000;
        }

        let rows = parse_csv_str(&csv).expect("generated CSV should parse");
        let summary = replay_rows(&rows);
        assert_eq!(summary.samples, rows.len());
        assert!(summary.max_altitude_m > 300.0);
        assert!(summary.max_climb_mps > 1.5);
        assert!(summary.max_descent_mps < -25.0);
        assert!(summary.transitions.iter().any(|tr| tr.to == FlightState::Climb));
        assert!(summary.transitions.iter().any(|tr| tr.to == FlightState::Freefall));
    }
}
