//! Sensor telemetry modules and shared reading types for skydiving instrumentation.

pub mod accelerometer;
pub mod barometer;
pub mod gyroscope;

pub use accelerometer::AccelerometerReading;
pub use barometer::BarometerReading;
pub use gyroscope::GyroscopeReading;

/// A timestamped reading produced by any onboard sensor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorReading<T> {
    /// Monotonic timestamp in milliseconds since logger start.
    pub timestamp_ms: u64,
    /// Sensor-specific payload.
    pub data: T,
}

impl<T> SensorReading<T> {
    /// Creates a new timestamped sensor reading.
    pub const fn new(timestamp_ms: u64, data: T) -> Self {
        Self { timestamp_ms, data }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensor_reading_preserves_timestamp_and_data() {
        let sample = SensorReading::new(
            1250,
            BarometerReading::new(616.4, 4000.0),
        );
        assert_eq!(sample.timestamp_ms, 1250);
        assert_eq!(sample.data.pressure_hpa, 616.4);
        assert_eq!(sample.data.altitude_m, 4000.0);
    }
}
