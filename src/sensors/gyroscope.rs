//! Three-axis angular velocity (gyroscope) telemetry.

/// Minimum target sampling rate for angular velocity tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MIN: u16 = 50;
/// Maximum target sampling rate for angular velocity tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MAX: u16 = 100;
/// Default nominal sampling rate within the 50-100 Hz target range (Hz).
pub const DEFAULT_SAMPLE_RATE_HZ: u16 = 100;

/// Three-axis angular velocity measurement in degrees per second (deg/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GyroscopeReading {
    /// Angular rate around the X axis (roll) in deg/s.
    pub x_dps: f32,
    /// Angular rate around the Y axis (pitch) in deg/s.
    pub y_dps: f32,
    /// Angular rate around the Z axis (yaw) in deg/s.
    pub z_dps: f32,
}

impl GyroscopeReading {
    /// Creates a new 3-axis gyroscope reading.
    pub const fn new(x_dps: f32, y_dps: f32, z_dps: f32) -> Self {
        Self { x_dps, y_dps, z_dps }
    }

    /// Returns the total angular velocity magnitude in deg/s.
    pub fn magnitude_dps(&self) -> f32 {
        (self.x_dps * self.x_dps + self.y_dps * self.y_dps + self.z_dps * self.z_dps).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_rate_constants_are_in_spec() {
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MIN, 50);
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MAX, 100);
        assert!((TARGET_SAMPLE_RATE_HZ_MIN..=TARGET_SAMPLE_RATE_HZ_MAX).contains(&DEFAULT_SAMPLE_RATE_HZ));
    }

    #[test]
    fn magnitude_computes_euclidean_norm() {
        let reading = GyroscopeReading::new(3.0, 4.0, 0.0);
        assert!((reading.magnitude_dps() - 5.0).abs() < 1e-5);
    }
}
