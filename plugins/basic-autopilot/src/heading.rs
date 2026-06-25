use crate::math::{clamp, heading_error_deg};

pub struct HeadingInput {
    pub heading_deg: f32,
    pub target_heading_deg: f32,
    pub roll_deg: f32,
}

pub struct HeadingOutput {
    pub yoke_roll_ratio: f32,
}

pub struct HeadingController {
    last_heading_error: Option<f32>,
}

impl HeadingController {
    pub fn new() -> Self {
        Self {
            last_heading_error: None,
        }
    }

    pub fn update(&mut self, input: HeadingInput, dt_seconds: f32) -> HeadingOutput {
        let dt = clamp(dt_seconds, 0.001, 0.25);

        let heading_error =
            heading_error_deg(input.target_heading_deg, input.heading_deg);

        let heading_derivative = self
            .last_heading_error
            .map(|last| (heading_error - last) / dt)
            .unwrap_or(0.0);

        self.last_heading_error = Some(heading_error);

        let desired_roll_deg = clamp(
            0.020 * heading_error + 0.004 * heading_derivative,
            -25.0,
            25.0,
        );

        let roll_error = desired_roll_deg - input.roll_deg;

        let yoke_roll_ratio = clamp(roll_error * 0.04, -0.5, 0.5);

        HeadingOutput { yoke_roll_ratio }
    }
}