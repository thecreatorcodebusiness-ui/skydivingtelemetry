//! Barometric pressure and altitude telemetry.

/// Minimum target sampling rate for barometric altitude tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MIN: u16 = 20;
/// Maximum target sampling rate for barometric altitude tracking (Hz).
pub const TARGET_SAMPLE_RATE_HZ_MAX: u16 = 50;
/// Default nominal sampling rate within the 20-50 Hz target range (Hz).
pub const DEFAULT_SAMPLE_RATE_HZ: u16 = 50;

/// Standard sea-level atmospheric pressure (hPa).
pub const SEA_LEVEL_PRESSURE_HPA: f32 = 1013.25;

/// Barometer measurement containing atmospheric pressure and derived altitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BarometerReading {
    /// Measured ambient pressure in hectopascals (hPa / mbar).
    pub pressure_hpa: f32,
    /// Estimated altitude above mean sea level (or reference ground) in meters.
    pub altitude_m: f32,
}

impl BarometerReading {
    /// Creates a new barometer reading from explicit pressure and altitude values.
    pub const fn new(pressure_hpa: f32, altitude_m: f32) -> Self {
        Self {
            pressure_hpa,
            altitude_m,
        }
    }

    /// Creates a reading and derives altitude using the standard barometric formula.
    pub fn from_pressure(pressure_hpa: f32, sea_level_pressure_hpa: f32) -> Self {
        let altitude_m = 44_330.0 * (1.0 - (pressure_hpa / sea_level_pressure_hpa).powf(0.1903));
        Self::new(pressure_hpa, altitude_m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_rate_constants_are_in_spec() {
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MIN, 20);
        assert_eq!(TARGET_SAMPLE_RATE_HZ_MAX, 50);
        assert!((TARGET_SAMPLE_RATE_HZ_MIN..=TARGET_SAMPLE_RATE_HZ_MAX).contains(&DEFAULT_SAMPLE_RATE_HZ));
    }

    #[test]
    fn altitude_at_sea_level_is_near_zero() {
        let reading = BarometerReading::from_pressure(SEA_LEVEL_PRESSURE_HPA, SEA_LEVEL_PRESSURE_HPA);
        assert!(reading.altitude_m.abs() < 0.01);
    }
}
