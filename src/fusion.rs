//! Sensor fusion for estimating vertical speed and skydive flight state.

use crate::processor::{FilteredTelemetryPacket, LowPassFilter};

/// High-level phase of a skydiving jump derived from fused telemetry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightState {
    Ground,
    Climb,
    Freefall,
    CanopyOpening,
    UnderCanopy,
    Landed,
}

/// Fused telemetry output combining vertical kinematics and classified flight state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusedTelemetry {
    /// Timestamp (ms) of the fused estimate.
    pub timestamp_ms: u64,
    /// Latest filtered altitude (m), if available.
    pub altitude_m: Option<f32>,
    /// Estimated vertical speed (m/s); negative indicates descent.
    pub vertical_speed_mps: f32,
    /// Magnitude of the latest filtered acceleration vector (g), if available.
    pub accel_magnitude_g: Option<f32>,
    /// Magnitude of the latest filtered angular velocity vector (deg/s), if available.
    pub gyro_magnitude_dps: Option<f32>,
    /// Classified phase of the jump.
    pub flight_state: FlightState,
    /// Whether the underlying packet reported a raw opening/impact shock.
    pub shock_detected: bool,
}

/// Fuses filtered barometer, accelerometer, and gyroscope packets to estimate
/// vertical speed and track skydiving flight state transitions.
#[derive(Debug, Clone)]
pub struct SensorFusion {
    prev_baro_sample: Option<(u64, f32)>,
    vertical_speed_filter: LowPassFilter,
    current_state: FlightState,
    has_been_airborne: bool,
}

impl Default for SensorFusion {
    fn default() -> Self {
        Self::new(0.4)
    }
}

impl SensorFusion {
    /// Creates a new sensor fusion estimator with the given vertical-speed smoothing factor.
    pub fn new(vspeed_alpha: f32) -> Self {
        Self {
            prev_baro_sample: None,
            vertical_speed_filter: LowPassFilter::new(vspeed_alpha),
            current_state: FlightState::Ground,
            has_been_airborne: false,
        }
    }

    /// Evaluates vertical speed and flight state from an aggregated [`FilteredTelemetryPacket`].
    pub fn update(&mut self, packet: &FilteredTelemetryPacket) -> FusedTelemetry {
        let mut altitude_m = None;

        if let Some(baro) = packet.barometer {
            let alt = baro.data.altitude_m;
            altitude_m = Some(alt);

            if let Some((prev_ts, prev_alt)) = self.prev_baro_sample {
                if baro.timestamp_ms > prev_ts {
                    let dt_s = (baro.timestamp_ms - prev_ts) as f32 / 1_000.0;
                    let raw_vspeed = (alt - prev_alt) / dt_s;
                    self.vertical_speed_filter.apply(raw_vspeed);
                    self.prev_baro_sample = Some((baro.timestamp_ms, alt));
                }
            } else {
                self.prev_baro_sample = Some((baro.timestamp_ms, alt));
            }
        }

        let vertical_speed_mps = self.vertical_speed_filter.value().unwrap_or(0.0);
        let accel_magnitude_g = packet.accelerometer.map(|a| a.data.magnitude_g());
        let gyro_magnitude_dps = packet.gyroscope.map(|g| g.data.magnitude_dps());

        self.current_state = self.classify_state(vertical_speed_mps, packet.shock_detected);
        if matches!(
            self.current_state,
            FlightState::Freefall | FlightState::CanopyOpening | FlightState::UnderCanopy
        ) {
            self.has_been_airborne = true;
        }

        FusedTelemetry {
            timestamp_ms: packet.timestamp_ms,
            altitude_m,
            vertical_speed_mps,
            accel_magnitude_g,
            gyro_magnitude_dps,
            flight_state: self.current_state,
            shock_detected: packet.shock_detected,
        }
    }

    /// Returns the most recently classified flight state.
    #[allow(dead_code)]
    pub const fn flight_state(&self) -> FlightState {
        self.current_state
    }

    /// Returns the latest smoothed vertical speed in m/s.
    #[allow(dead_code)]
    pub fn vertical_speed_mps(&self) -> f32 {
        self.vertical_speed_filter.value().unwrap_or(0.0)
    }

    /// Clears internal history and returns the estimator to [`FlightState::Ground`].
    #[allow(dead_code)]
    pub fn reset(&mut self) {
        self.prev_baro_sample = None;
        self.vertical_speed_filter.reset();
        self.current_state = FlightState::Ground;
        self.has_been_airborne = false;
    }

    fn classify_state(&self, vspeed_mps: f32, shock_detected: bool) -> FlightState {
        if shock_detected
            && (self.current_state == FlightState::Freefall || vspeed_mps <= -20.0)
        {
            return FlightState::CanopyOpening;
        }

        if vspeed_mps > 1.5 {
            FlightState::Climb
        } else if vspeed_mps <= -25.0 {
            FlightState::Freefall
        } else if vspeed_mps <= -2.0 {
            FlightState::UnderCanopy
        } else if self.has_been_airborne && vspeed_mps.abs() <= 1.0 {
            FlightState::Landed
        } else {
            FlightState::Ground
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensors::{BarometerReading, SensorReading};

    fn baro_packet(timestamp_ms: u64, altitude_m: f32, shock_detected: bool) -> FilteredTelemetryPacket {
        FilteredTelemetryPacket {
            timestamp_ms,
            barometer: Some(SensorReading::new(
                timestamp_ms,
                BarometerReading::new(1013.25, altitude_m),
            )),
            accelerometer: None,
            gyroscope: None,
            shock_detected,
            recommended_accel_rate_hz: if shock_detected { 200 } else { 100 },
        }
    }

    #[test]
    fn fusion_tracks_climb_freefall_opening_canopy_and_landing() {
        let mut fusion = SensorFusion::new(1.0); // No lag for deterministic transition assertions.

        // Initial sample stays on Ground.
        let s0 = fusion.update(&baro_packet(0, 100.0, false));
        assert_eq!(s0.flight_state, FlightState::Ground);
        assert_eq!(s0.vertical_speed_mps, 0.0);

        // Climbing at +5 m/s.
        let s1 = fusion.update(&baro_packet(1_000, 105.0, false));
        assert_eq!(s1.flight_state, FlightState::Climb);
        assert!((s1.vertical_speed_mps - 5.0).abs() < 1e-4);

        // Freefall at -50 m/s.
        let s2 = fusion.update(&baro_packet(2_000, 55.0, false));
        assert_eq!(s2.flight_state, FlightState::Freefall);
        assert!((s2.vertical_speed_mps + 50.0).abs() < 1e-4);

        // Canopy opening shock during high-speed descent.
        let s3 = fusion.update(&baro_packet(3_000, 25.0, true));
        assert_eq!(s3.flight_state, FlightState::CanopyOpening);

        // Stabilized descent under canopy at -5 m/s.
        let s4 = fusion.update(&baro_packet(4_000, 20.0, false));
        assert_eq!(s4.flight_state, FlightState::UnderCanopy);

        // Stationary on the ground after jump.
        let s5 = fusion.update(&baro_packet(5_000, 20.0, false));
        assert_eq!(s5.flight_state, FlightState::Landed);
    }

    #[test]
    fn reset_restores_ground_state() {
        let mut fusion = SensorFusion::default();
        fusion.update(&baro_packet(0, 4_000.0, false));
        fusion.update(&baro_packet(1_000, 3_940.0, false));
        assert_eq!(fusion.flight_state(), FlightState::Freefall);

        fusion.reset();
        assert_eq!(fusion.flight_state(), FlightState::Ground);
        assert_eq!(fusion.vertical_speed_mps(), 0.0);
    }
}
