use crate::math::clamp;

pub struct LowPassFilter {
    value: f32,
    initialized: bool,
    time_constant_seconds: f32,
}

impl LowPassFilter {
    pub fn new(time_constant_seconds: f32) -> Self {
        Self {
            value: 0.0,
            initialized: false,
            time_constant_seconds,
        }
    }

    pub fn update(&mut self, input: f32, dt: f32) -> f32 {
        if !self.initialized {
            self.value = input;
            self.initialized = true;
            return self.value;
        }

        let alpha = clamp(
            dt / (dt + self.time_constant_seconds.max(0.001)),
            0.0,
            1.0,
        );

        self.value += alpha * (input - self.value);
        self.value
    }
}

pub struct VerticalSpeedEstimator {
    last_altitude_ft: Option<f32>,
    filter: LowPassFilter,
}

impl VerticalSpeedEstimator {
    pub fn new() -> Self {
        Self {
            last_altitude_ft: None,
            filter: LowPassFilter::new(0.75),
        }
    }

    pub fn update(
        &mut self,
        altitude_ft: f32,
        sim_vertical_speed_fpm: Option<f32>,
        dt: f32,
    ) -> f32 {
        let measured_vs_fpm = if let Some(vs) = sim_vertical_speed_fpm {
            clamp(vs, -5000.0, 5000.0)
        } else {
            self.last_altitude_ft
                .map(|last_altitude_ft| {
                    let vertical_speed_fps = (altitude_ft - last_altitude_ft) / dt;
                    clamp(vertical_speed_fps * 60.0, -5000.0, 5000.0)
                })
                .unwrap_or(0.0)
        };

        self.last_altitude_ft = Some(altitude_ft);
        self.filter.update(measured_vs_fpm, dt)
    }
}