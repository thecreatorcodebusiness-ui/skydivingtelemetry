//! Real-time telemetry aggregation, rolling average smoothing, and noise filtration.

use std::collections::VecDeque;

use crate::sensors::{
    accelerometer, AccelerometerReading, BarometerReading, GyroscopeReading, SensorReading,
};

/// Fixed-size rolling (simple moving) average window.
#[derive(Debug, Clone)]
pub struct RollingAverage {
    window_size: usize,
    samples: VecDeque<f32>,
}

impl RollingAverage {
    /// Creates a new rolling average with at least 1 sample in its window.
    pub fn new(window_size: usize) -> Self {
        let capacity = window_size.max(1);
        Self {
            window_size: capacity,
            samples: VecDeque::with_capacity(capacity),
        }
    }

    /// Inserts a new sample, evicting the oldest if full, and returns the updated mean.
    pub fn push(&mut self, value: f32) -> f32 {
        if self.samples.len() == self.window_size {
            self.samples.pop_front();
        }
        self.samples.push_back(value);
        self.mean().unwrap_or(value)
    }

    /// Returns the current arithmetic mean, or `None` if no samples have been recorded.
    pub fn mean(&self) -> Option<f32> {
        if self.samples.is_empty() {
            return None;
        }
        let sum: f32 = self.samples.iter().copied().sum();
        Some(sum / self.samples.len() as f32)
    }

    /// Returns the number of samples currently stored in the window.
    #[allow(dead_code)]
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// Returns `true` if the window contains no samples.
    #[allow(dead_code)]
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// Removes all buffered samples.
    #[allow(dead_code)]
    pub fn clear(&mut self) {
        self.samples.clear();
    }
}

/// First-order exponential moving average (low-pass) filter for noise suppression.
#[derive(Debug, Clone, Copy)]
pub struct LowPassFilter {
    alpha: f32,
    state: Option<f32>,
}

impl LowPassFilter {
    /// Creates a new low-pass filter with smoothing factor `alpha` clamped to `(0.0, 1.0]`.
    ///
    /// Lower `alpha` values smooth more aggressively; `1.0` disables smoothing.
    pub fn new(alpha: f32) -> Self {
        Self {
            alpha: alpha.clamp(f32::EPSILON, 1.0),
            state: None,
        }
    }

    /// Filters `sample` and returns the updated estimate.
    pub fn apply(&mut self, sample: f32) -> f32 {
        let next = match self.state {
            Some(prev) => prev + self.alpha * (sample - prev),
            None => sample,
        };
        self.state = Some(next);
        next
    }

    /// Returns the most recent filtered value, if any.
    pub fn value(&self) -> Option<f32> {
        self.state
    }

    /// Resets the internal filter state.
    #[allow(dead_code)]
    pub fn reset(&mut self) {
        self.state = None;
    }
}

/// Suppresses small noise fluctuations around zero within `[-threshold, threshold]`.
pub fn apply_deadband(value: f32, threshold: f32) -> f32 {
    if value.abs() < threshold.abs() {
        0.0
    } else {
        value
    }
}

/// Configuration parameters for [`TelemetryProcessor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProcessorConfig {
    /// Rolling window size for barometer pressure and altitude readings.
    pub baro_window: usize,
    /// Low-pass filter alpha for barometer readings.
    pub baro_alpha: f32,
    /// Rolling window size for accelerometer readings.
    pub accel_window: usize,
    /// Low-pass filter alpha for accelerometer readings.
    pub accel_alpha: f32,
    /// Rolling window size for gyroscope readings.
    pub gyro_window: usize,
    /// Low-pass filter alpha for gyroscope readings.
    pub gyro_alpha: f32,
    /// Deadband threshold in deg/s to suppress stationary gyroscope jitter.
    pub gyro_deadband_dps: f32,
    /// Shock detection threshold in g evaluated against raw acceleration magnitude.
    pub shock_threshold_g: f32,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            baro_window: 5,
            baro_alpha: 0.25,
            accel_window: 5,
            accel_alpha: 0.35,
            gyro_window: 5,
            gyro_alpha: 0.30,
            gyro_deadband_dps: 0.5,
            shock_threshold_g: accelerometer::DEFAULT_SHOCK_THRESHOLD_G,
        }
    }
}

/// Aggregated snapshot combining the latest filtered readings from all sensors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilteredTelemetryPacket {
    /// Timestamp (ms) of the aggregated packet.
    pub timestamp_ms: u64,
    /// Latest filtered barometer reading, if received.
    pub barometer: Option<SensorReading<BarometerReading>>,
    /// Latest filtered accelerometer reading, if received.
    pub accelerometer: Option<SensorReading<AccelerometerReading>>,
    /// Latest filtered gyroscope reading, if received.
    pub gyroscope: Option<SensorReading<GyroscopeReading>>,
    /// `true` when the latest raw accelerometer reading met or exceeded the shock threshold.
    pub shock_detected: bool,
    /// Recommended accelerometer capture rate (Hz) based on shock state.
    pub recommended_accel_rate_hz: u16,
}

#[derive(Debug, Clone)]
struct AxisFilter {
    low_pass: LowPassFilter,
    rolling: RollingAverage,
}

impl AxisFilter {
    fn new(alpha: f32, window_size: usize) -> Self {
        Self {
            low_pass: LowPassFilter::new(alpha),
            rolling: RollingAverage::new(window_size),
        }
    }

    fn update(&mut self, raw: f32) -> f32 {
        let smoothed = self.low_pass.apply(raw);
        self.rolling.push(smoothed)
    }

    #[allow(dead_code)]
    fn reset(&mut self) {
        self.low_pass.reset();
        self.rolling.clear();
    }
}

/// Aggregates and filters incoming barometer, accelerometer, and gyroscope packets.
#[derive(Debug, Clone)]
pub struct TelemetryProcessor {
    config: ProcessorConfig,
    baro_pressure: AxisFilter,
    baro_altitude: AxisFilter,
    accel_x: AxisFilter,
    accel_y: AxisFilter,
    accel_z: AxisFilter,
    gyro_x: AxisFilter,
    gyro_y: AxisFilter,
    gyro_z: AxisFilter,
    latest_baro: Option<SensorReading<BarometerReading>>,
    latest_accel: Option<SensorReading<AccelerometerReading>>,
    latest_gyro: Option<SensorReading<GyroscopeReading>>,
    last_shock_detected: bool,
}

impl Default for TelemetryProcessor {
    fn default() -> Self {
        Self::new(ProcessorConfig::default())
    }
}

impl TelemetryProcessor {
    /// Creates a new processing pipeline configured with `config`.
    pub fn new(config: ProcessorConfig) -> Self {
        Self {
            config,
            baro_pressure: AxisFilter::new(config.baro_alpha, config.baro_window),
            baro_altitude: AxisFilter::new(config.baro_alpha, config.baro_window),
            accel_x: AxisFilter::new(config.accel_alpha, config.accel_window),
            accel_y: AxisFilter::new(config.accel_alpha, config.accel_window),
            accel_z: AxisFilter::new(config.accel_alpha, config.accel_window),
            gyro_x: AxisFilter::new(config.gyro_alpha, config.gyro_window),
            gyro_y: AxisFilter::new(config.gyro_alpha, config.gyro_window),
            gyro_z: AxisFilter::new(config.gyro_alpha, config.gyro_window),
            latest_baro: None,
            latest_accel: None,
            latest_gyro: None,
            last_shock_detected: false,
        }
    }

    /// Filters and records a barometer reading, returning the smoothed sample.
    pub fn ingest_barometer(
        &mut self,
        reading: SensorReading<BarometerReading>,
    ) -> SensorReading<BarometerReading> {
        let filtered = SensorReading::new(
            reading.timestamp_ms,
            BarometerReading::new(
                self.baro_pressure.update(reading.data.pressure_hpa),
                self.baro_altitude.update(reading.data.altitude_m),
            ),
        );
        self.latest_baro = Some(filtered);
        filtered
    }

    /// Filters and records an accelerometer reading, evaluating shock detection on the raw sample.
    pub fn ingest_accelerometer(
        &mut self,
        reading: SensorReading<AccelerometerReading>,
    ) -> SensorReading<AccelerometerReading> {
        // Check shock on raw data so brief opening shocks are not masked by smoothing.
        self.last_shock_detected = reading
            .data
            .exceeds_shock_threshold(self.config.shock_threshold_g);

        let filtered = SensorReading::new(
            reading.timestamp_ms,
            AccelerometerReading::new(
                self.accel_x.update(reading.data.x_g),
                self.accel_y.update(reading.data.y_g),
                self.accel_z.update(reading.data.z_g),
            ),
        );
        self.latest_accel = Some(filtered);
        filtered
    }

    /// Filters and records a gyroscope reading with deadband noise suppression.
    pub fn ingest_gyroscope(
        &mut self,
        reading: SensorReading<GyroscopeReading>,
    ) -> SensorReading<GyroscopeReading> {
        let deadband = self.config.gyro_deadband_dps;
        let filtered = SensorReading::new(
            reading.timestamp_ms,
            GyroscopeReading::new(
                apply_deadband(self.gyro_x.update(reading.data.x_dps), deadband),
                apply_deadband(self.gyro_y.update(reading.data.y_dps), deadband),
                apply_deadband(self.gyro_z.update(reading.data.z_dps), deadband),
            ),
        );
        self.latest_gyro = Some(filtered);
        filtered
    }

    /// Ingests any combination of sensor readings available at the current tick and aggregates them.
    #[allow(dead_code)]
    pub fn process_batch(
        &mut self,
        timestamp_ms: u64,
        baro: Option<SensorReading<BarometerReading>>,
        accel: Option<SensorReading<AccelerometerReading>>,
        gyro: Option<SensorReading<GyroscopeReading>>,
    ) -> FilteredTelemetryPacket {
        if let Some(sample) = baro {
            self.ingest_barometer(sample);
        }
        if let Some(sample) = accel {
            self.ingest_accelerometer(sample);
        }
        if let Some(sample) = gyro {
            self.ingest_gyroscope(sample);
        }
        self.aggregate(timestamp_ms)
    }

    /// Returns the latest aggregated filtered telemetry snapshot for `timestamp_ms`.
    pub fn aggregate(&self, timestamp_ms: u64) -> FilteredTelemetryPacket {
        let recommended_accel_rate_hz = if self.last_shock_detected {
            accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX
        } else {
            accelerometer::DEFAULT_SAMPLE_RATE_HZ
        };

        FilteredTelemetryPacket {
            timestamp_ms,
            barometer: self.latest_baro,
            accelerometer: self.latest_accel,
            gyroscope: self.latest_gyro,
            shock_detected: self.last_shock_detected,
            recommended_accel_rate_hz,
        }
    }

    /// Clears all rolling windows, filter states, and cached readings.
    #[allow(dead_code)]
    pub fn reset(&mut self) {
        self.baro_pressure.reset();
        self.baro_altitude.reset();
        self.accel_x.reset();
        self.accel_y.reset();
        self.accel_z.reset();
        self.gyro_x.reset();
        self.gyro_y.reset();
        self.gyro_z.reset();
        self.latest_baro = None;
        self.latest_accel = None;
        self.latest_gyro = None;
        self.last_shock_detected = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rolling_average_tracks_window_accurately() {
        let mut avg = RollingAverage::new(3);
        assert!(avg.is_empty());
        assert_eq!(avg.mean(), None);

        assert!((avg.push(10.0) - 10.0).abs() < 1e-5);
        assert!((avg.push(20.0) - 15.0).abs() < 1e-5);
        assert!((avg.push(30.0) - 20.0).abs() < 1e-5);
        assert_eq!(avg.len(), 3);

        // Evicts 10.0 -> window is [20.0, 30.0, 40.0]
        assert!((avg.push(40.0) - 30.0).abs() < 1e-5);
        avg.clear();
        assert!(avg.is_empty());
    }

    #[test]
    fn low_pass_filter_smooths_step_change() {
        let mut lpf = LowPassFilter::new(0.25);
        assert_eq!(lpf.value(), None);
        assert!((lpf.apply(100.0) - 100.0).abs() < 1e-5);
        assert!((lpf.apply(120.0) - 105.0).abs() < 1e-5);
        assert!(lpf.value().unwrap() < 120.0);
        lpf.reset();
        assert_eq!(lpf.value(), None);
    }

    #[test]
    fn deadband_suppresses_micro_noise() {
        assert_eq!(apply_deadband(0.2, 0.5), 0.0);
        assert_eq!(apply_deadband(-0.49, 0.5), 0.0);
        assert_eq!(apply_deadband(0.6, 0.5), 0.6);
        assert_eq!(apply_deadband(-1.2, 0.5), -1.2);
    }

    #[test]
    fn processor_aggregates_filters_and_detects_raw_shock() {
        let mut processor = TelemetryProcessor::default();

        // Feed a steady sample first.
        let packet1 = processor.process_batch(
            100,
            Some(SensorReading::new(100, BarometerReading::new(616.4, 4000.0))),
            Some(SensorReading::new(100, AccelerometerReading::new(0.0, 0.0, 1.0))),
            Some(SensorReading::new(100, GyroscopeReading::new(0.2, -0.1, 0.3))),
        );
        assert!(!packet1.shock_detected);
        assert_eq!(
            packet1.recommended_accel_rate_hz,
            accelerometer::DEFAULT_SAMPLE_RATE_HZ
        );
        // Gyro jitter under 0.5 deg/s deadband is clamped to zero.
        let gyro = packet1.gyroscope.unwrap().data;
        assert_eq!(gyro.x_dps, 0.0);
        assert_eq!(gyro.y_dps, 0.0);
        assert_eq!(gyro.z_dps, 0.0);

        // Inject a sharp opening shock spike: raw detection triggers 200 Hz
        // even though the filtered Z acceleration stays smoothed below raw 6.0g.
        let packet2 = processor.process_batch(
            110,
            Some(SensorReading::new(110, BarometerReading::new(620.0, 3950.0))),
            Some(SensorReading::new(110, AccelerometerReading::new(0.0, 0.0, 6.0))),
            Some(SensorReading::new(110, GyroscopeReading::new(12.0, 0.0, 0.0))),
        );
        assert!(packet2.shock_detected);
        assert_eq!(
            packet2.recommended_accel_rate_hz,
            accelerometer::SHOCK_SAMPLE_RATE_HZ_MAX
        );
        let filtered_z = packet2.accelerometer.unwrap().data.z_g;
        assert!(filtered_z > 1.0 && filtered_z < 6.0);

        processor.reset();
        let after_reset = processor.aggregate(120);
        assert!(after_reset.barometer.is_none());
        assert!(after_reset.accelerometer.is_none());
        assert!(after_reset.gyroscope.is_none());
        assert!(!after_reset.shock_detected);
    }
}
