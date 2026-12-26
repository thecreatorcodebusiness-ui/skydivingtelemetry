//! Android sensor manager abstraction bridging raw sensor events into [`TelemetryProcessor`].

use crate::processor::{FilteredTelemetryPacket, TelemetryProcessor};
use crate::sensors::{
    accelerometer, barometer, gyroscope, AccelerometerReading, BarometerReading, GyroscopeReading,
    SensorReading,
};

/// Raw sensor event payload mirroring events delivered by Android's `SensorManager`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AndroidSensorEvent {
    /// Ambient pressure reading in hectopascals (hPa).
    Barometer {
        timestamp_ms: u64,
        pressure_hpa: f32,
    },
    /// Three-axis linear acceleration reading in g.
    Accelerometer {
        timestamp_ms: u64,
        x_g: f32,
        y_g: f32,
        z_g: f32,
    },
    /// Three-axis angular velocity reading in deg/s.
    Gyroscope {
        timestamp_ms: u64,
        x_dps: f32,
        y_dps: f32,
        z_dps: f32,
    },
}

impl AndroidSensorEvent {
    /// Returns the monotonic timestamp (ms) carried by this event.
    pub const fn timestamp_ms(&self) -> u64 {
        match *self {
            Self::Barometer { timestamp_ms, .. }
            | Self::Accelerometer { timestamp_ms, .. }
            | Self::Gyroscope { timestamp_ms, .. } => timestamp_ms,
        }
    }
}

/// Manages sensor sampling rates and adapts Android sensor events into the telemetry pipeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AndroidSensorManager {
    baro_rate_hz: u16,
    accel_rate_hz: u16,
    gyro_rate_hz: u16,
    sea_level_pressure_hpa: f32,
}

impl Default for AndroidSensorManager {
    fn default() -> Self {
        Self::new(
            barometer::DEFAULT_SAMPLE_RATE_HZ,
            accelerometer::DEFAULT_SAMPLE_RATE_HZ,
            gyroscope::DEFAULT_SAMPLE_RATE_HZ,
        )
    }
}

impl AndroidSensorManager {
    /// Creates a sensor manager with rates clamped to each sensor's target operating bounds.
    pub fn new(baro_rate_hz: u16, accel_rate_hz: u16, gyro_rate_hz: u16) -> Self {
        Self {
            baro_rate_hz: baro_rate_hz.clamp(
                barometer::TARGET_SAMPLE_RATE_HZ_MIN,
                barometer::TARGET_SAMPLE_RATE_HZ_MAX,
            ),
            accel_rate_hz: accel_rate_hz.clamp(
                accelerometer::TARGET_SAMPLE_RATE_HZ_MIN,
                accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX,
            ),
            gyro_rate_hz: gyro_rate_hz.clamp(
                gyroscope::TARGET_SAMPLE_RATE_HZ_MIN,
                gyroscope::TARGET_SAMPLE_RATE_HZ_MAX,
            ),
            sea_level_pressure_hpa: barometer::SEA_LEVEL_PRESSURE_HPA,
        }
    }

    /// Returns the active barometer sampling rate (Hz).
    pub const fn baro_rate_hz(&self) -> u16 {
        self.baro_rate_hz
    }

    /// Returns the active accelerometer sampling rate (Hz).
    pub const fn accel_rate_hz(&self) -> u16 {
        self.accel_rate_hz
    }

    /// Returns the active gyroscope sampling rate (Hz).
    pub const fn gyro_rate_hz(&self) -> u16 {
        self.gyro_rate_hz
    }

    /// Sets the reference sea-level pressure (hPa) used for barometric altitude conversion.
    #[allow(dead_code)]
    pub fn set_sea_level_pressure_hpa(&mut self, pressure_hpa: f32) {
        self.sea_level_pressure_hpa = pressure_hpa;
    }

    /// Converts and ingests a single Android sensor event through `processor`,
    /// dynamically updating the accelerometer rate on high-G shock events.
    pub fn handle_event(
        &mut self,
        processor: &mut TelemetryProcessor,
        event: AndroidSensorEvent,
    ) -> FilteredTelemetryPacket {
        let ts = event.timestamp_ms();
        let packet = match event {
            AndroidSensorEvent::Barometer {
                timestamp_ms,
                pressure_hpa,
            } => {
                let reading = SensorReading::new(
                    timestamp_ms,
                    BarometerReading::from_pressure(pressure_hpa, self.sea_level_pressure_hpa),
                );
                processor.ingest_barometer(reading);
                processor.aggregate(ts)
            }
            AndroidSensorEvent::Accelerometer {
                timestamp_ms,
                x_g,
                y_g,
                z_g,
            } => {
                let reading =
                    SensorReading::new(timestamp_ms, AccelerometerReading::new(x_g, y_g, z_g));
                processor.ingest_accelerometer(reading);
                processor.aggregate(ts)
            }
            AndroidSensorEvent::Gyroscope {
                timestamp_ms,
                x_dps,
                y_dps,
                z_dps,
            } => {
                let reading =
                    SensorReading::new(timestamp_ms, GyroscopeReading::new(x_dps, y_dps, z_dps));
                processor.ingest_gyroscope(reading);
                processor.aggregate(ts)
            }
        };

        self.accel_rate_hz = packet.recommended_accel_rate_hz;
        packet
    }

    /// Processes a slice of Android sensor events in order and returns the final aggregated packet.
    pub fn process_events(
        &mut self,
        processor: &mut TelemetryProcessor,
        events: &[AndroidSensorEvent],
    ) -> Option<FilteredTelemetryPacket> {
        let mut latest = None;
        for &event in events {
            latest = Some(self.handle_event(processor, event));
        }
        latest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manager_clamps_initial_sampling_rates() {
        let mgr = AndroidSensorManager::new(5, 500, 10);
        assert_eq!(mgr.baro_rate_hz(), barometer::TARGET_SAMPLE_RATE_HZ_MIN);
        assert_eq!(mgr.accel_rate_hz(), accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX);
        assert_eq!(mgr.gyro_rate_hz(), gyroscope::TARGET_SAMPLE_RATE_HZ_MIN);
    }

    #[test]
    fn manager_boosts_accel_rate_on_shock_and_restores_after() {
        let mut mgr = AndroidSensorManager::default();
        let mut processor = TelemetryProcessor::default();

        let shock = AndroidSensorEvent::Accelerometer {
            timestamp_ms: 100,
            x_g: 0.0,
            y_g: 0.0,
            z_g: 5.5,
        };
        let packet = mgr.handle_event(&mut processor, shock);
        assert!(packet.shock_detected);
        assert_eq!(mgr.accel_rate_hz(), accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX);

        let calm = AndroidSensorEvent::Accelerometer {
            timestamp_ms: 105,
            x_g: 0.0,
            y_g: 0.0,
            z_g: 1.0,
        };
        let packet = mgr.handle_event(&mut processor, calm);
        assert!(!packet.shock_detected);
        assert_eq!(mgr.accel_rate_hz(), accelerometer::DEFAULT_SAMPLE_RATE_HZ);
    }
}
