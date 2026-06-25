pub fn clamp(value: f32, min_value: f32, max_value: f32) -> f32 {
    value.max(min_value).min(max_value)
}

pub fn slew(current: f32, target: f32, max_rate_per_second: f32, dt: f32) -> f32 {
    let max_delta = max_rate_per_second * dt;
    clamp(target, current - max_delta, current + max_delta)
}

pub fn decay_multiplier(rate_per_second: f32, dt: f32) -> f32 {
    clamp(1.0 - rate_per_second * dt, 0.0, 1.0)
}

pub fn heading_error_deg(target: f32, current: f32) -> f32 {
    let mut error = target - current;

    while error > 180.0 {
        error -= 360.0;
    }

    while error < -180.0 {
        error += 360.0;
    }

    error
}