//! Three-axis linear acceleration telemetry and shock detection settings.

/// Minimum target nominal sampling rate for acceleration tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MIN: u16 = 50;
/// Maximum target nominal sampling rate for acceleration tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MAX: u16 = 100;
/// Default nominal sampling rate within the 50-100 Hz target range (Hz).
pub const DEFAULT_SAMPLE_RATE_HZ: u16 = 100;

/// Maximum elevated sampling rate when a high-G shock event is detected (Hz).
pub const SHOCK_SAMPLE_RATE_HZ_MAX: u16 = 200;
/// Default total acceleration threshold (in G) that triggers shock-rate capture.
pub const DEFAULT_SHOCK_THRESHOLD_G: f32 = 4.0;

/// Three-axis acceleration measurement expressed in standard gravities (g).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelerometerReading {
    /// Acceleration along the X axis (g).
    pub x_g: f32,
    /// Acceleration along the Y axis (g).
    pub y_g: f32,
    /// Acceleration along the Z axis (g).
    pub z_g: f32,
}

impl AccelerometerReading {
    /// Creates a new 3-axis accelerometer reading.
    pub const fn new(x_g: f32, y_g: f32, z_g: f32) -> Self {
        Self { x_g, y_g, z_g }
    }

    /// Returns the total acceleration vector magnitude in g.
    pub fn magnitude_g(&self) -> f32 {
        (self.x_g * self.x_g + self.y_g * self.y_g + self.z_g * self.z_g).sqrt()
    }

    /// Returns `true` if the total acceleration magnitude meets or exceeds `threshold_g`.
    pub fn exceeds_shock_threshold(&self, threshold_g: f32) -> bool {
        self.magnitude_g() >= threshold_g
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_rate_and_shock_constants_are_in_spec() {
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MIN, 50);
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MAX, 100);
        assert_eq!(SHOCK_SAMPLE_RATE_HZ_MAX, 200);
        assert!((TARGET_SAMPLE_RATE_HZ_MIN..=TARGET_SAMPLE_RATE_HZ_MAX).contains(&DEFAULT_SAMPLE_RATE_HZ));
    }

    #[test]
    fn shock_threshold_detection_works() {
        let steady = AccelerometerReading::new(0.0, 0.0, 1.0);
        assert!(!steady.exceeds_shock_threshold(DEFAULT_SHOCK_THRESHOLD_G));

        let opening_shock = AccelerometerReading::new(0.5, 0.5, 5.0);
        assert!(opening_shock.exceeds_shock_threshold(DEFAULT_SHOCK_THRESHOLD_G));
    }
}
