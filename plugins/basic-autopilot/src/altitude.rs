use crate::filters::VerticalSpeedEstimator;
use crate::math::{clamp, decay_multiplier, slew};

pub struct AltitudeInput {
    pub altitude_ft: f32,
    pub target_altitude_ft: f32,

    /*
        Optional.

        If the sim provides vertical_speed_fpm, use it.
        If not, the controller estimates it from altitude change.
    */
    pub vertical_speed_fpm: Option<f32>,

    /*
        Optional.

        If the sim provides airspeed_kt, we use it only as a safety limiter.
        If not provided, the controller still works.
    */
    pub airspeed_kt: Option<f32>,
}

pub struct AltitudeOutput {
    pub altitude_error_ft: f32,
    pub vertical_speed_fpm: f32,
    pub target_vertical_speed_fpm: f32,
    pub yoke_pitch_ratio: f32,
    pub throttle_ratio: f32,
}

pub struct AltitudeController {
    vertical_speed_estimator: VerticalSpeedEstimator,

    /*
        This is not a raw altitude integral.

        It is a small pitch trim that adapts only when the aircraft fails
        to achieve the requested vertical speed.
    */
    pitch_trim: f32,

    last_pitch_command: f32,
}

impl AltitudeController {
    pub fn new() -> Self {
        Self {
            vertical_speed_estimator: VerticalSpeedEstimator::new(),
            pitch_trim: 0.0,
            last_pitch_command: 0.0,
        }
    }

    pub fn update(&mut self, input: AltitudeInput, dt_seconds: f32) -> AltitudeOutput {
        let dt = clamp(dt_seconds, 0.001, 0.25);

        let altitude_error_ft = input.target_altitude_ft - input.altitude_ft;

        let vertical_speed_fpm = self.vertical_speed_estimator.update(
            input.altitude_ft,
            input.vertical_speed_fpm,
            dt,
        );

        let target_vertical_speed_fpm = Self::target_vertical_speed(altitude_error_ft);

        let vertical_speed_error_fpm =
            target_vertical_speed_fpm - vertical_speed_fpm;

        /*
            Adaptive trim.

            This is the part that prevents:
            "below target but the aircraft just stops climbing."

            If target VS is 800 fpm and actual VS is 100 fpm,
            trim increases until the aircraft actually climbs.
        */
        if altitude_error_ft.abs() < 15.0 {
            self.pitch_trim *= decay_multiplier(2.0, dt);
        } else {
            let trim_gain = if altitude_error_ft.abs() > 120.0 {
                0.000020
            } else {
                0.000010
            };

            self.pitch_trim += vertical_speed_error_fpm * trim_gain * dt;
        }

        /*
            Trim limits change near capture.

            Far below target, positive trim is allowed.
            Near target, trim is reduced.
            Above target, positive trim is mostly removed.
        */
        let (trim_min, trim_max) = if altitude_error_ft > 250.0 {
            (-0.04, 0.16)
        } else if altitude_error_ft > 80.0 {
            (-0.04, 0.11)
        } else if altitude_error_ft > 20.0 {
            (-0.04, 0.06)
        } else if altitude_error_ft > -30.0 {
            (-0.05, 0.03)
        } else {
            (-0.08, 0.00)
        };

        self.pitch_trim = clamp(self.pitch_trim, trim_min, trim_max);

        let feed_forward_pitch =
            Self::feed_forward_pitch(target_vertical_speed_fpm);

        let vertical_speed_correction =
            vertical_speed_error_fpm * 0.000095;

        let mut pitch_target =
            feed_forward_pitch + vertical_speed_correction + self.pitch_trim;

        /*
            Hard rules.

            If meaningfully below target, never allow weak or negative pitch.
            This directly fixes "why not continue climbing?"
        */
        if altitude_error_ft > 500.0 {
            pitch_target = pitch_target.max(0.24);
        } else if altitude_error_ft > 300.0 {
            pitch_target = pitch_target.max(0.20);
        } else if altitude_error_ft > 160.0 {
            pitch_target = pitch_target.max(0.15);
        } else if altitude_error_ft > 80.0 {
            pitch_target = pitch_target.max(0.10);
        } else if altitude_error_ft > 35.0 {
            pitch_target = pitch_target.max(0.055);
        }

        /*
            Above target, correct gently.

            Do not dive. The old versions dropped from 2100 to 1750 because
            they overcorrected after overshoot.
        */
        if altitude_error_ft < -250.0 {
            pitch_target = pitch_target.min(-0.075);
        } else if altitude_error_ft < -120.0 {
            pitch_target = pitch_target.min(-0.050);
        } else if altitude_error_ft < -50.0 {
            pitch_target = pitch_target.min(-0.025);
        }

        let (pitch_min, pitch_max) =
            Self::pitch_limits(altitude_error_ft, input.airspeed_kt);

        pitch_target = clamp(pitch_target, pitch_min, pitch_max);

        /*
            Slew limit.

            Prevents sudden yoke jumps, but still lets the controller react.
        */
        let pitch_slew_rate = if altitude_error_ft.abs() > 120.0 {
            0.30
        } else {
            0.16
        };

        let yoke_pitch_ratio =
            slew(self.last_pitch_command, pitch_target, pitch_slew_rate, dt);

        self.last_pitch_command = yoke_pitch_ratio;

        let throttle_ratio =
            Self::throttle_for_altitude(altitude_error_ft, input.airspeed_kt);

        AltitudeOutput {
            altitude_error_ft,
            vertical_speed_fpm,
            target_vertical_speed_fpm,
            yoke_pitch_ratio,
            throttle_ratio,
        }
    }

    fn target_vertical_speed(altitude_error_ft: f32) -> f32 {
        /*
            Altitude capture profile.

            From 1000 -> 2000:
            - far away: ~800 fpm climb
            - closer: gradually lower VS target
            - near target: small capture rate
            - above target: gentle descent only

            This avoids both:
            - stopping below target
            - blasting through target then diving
        */

        if altitude_error_ft > 0.0 {
            clamp(altitude_error_ft * 2.0, 0.0, 820.0)
        } else {
            clamp(altitude_error_ft * 1.15, -320.0, 0.0)
        }
    }

    fn feed_forward_pitch(target_vertical_speed_fpm: f32) -> f32 {
        if target_vertical_speed_fpm > 20.0 {
            0.035 + target_vertical_speed_fpm * 0.00022
        } else if target_vertical_speed_fpm < -20.0 {
            target_vertical_speed_fpm * 0.00011
        } else {
            0.0
        }
    }

    fn pitch_limits(
        altitude_error_ft: f32,
        airspeed_kt: Option<f32>,
    ) -> (f32, f32) {
        /*
            Optional speed protection.

            If airspeed exists and gets low, reduce max nose-up.
            If airspeed is not provided, do not assume anything.
        */
        let speed_limited_max_pitch = match airspeed_kt {
            Some(speed) if speed < 55.0 => 0.08,
            Some(speed) if speed < 65.0 => 0.14,
            Some(speed) if speed < 75.0 => 0.24,
            _ => 0.40,
        };

        let base_max_pitch_up: f32 = if altitude_error_ft > 300.0 {
            0.38
        } else if altitude_error_ft > 120.0 {
            0.30
        } else if altitude_error_ft > 40.0 {
            0.20
        } else {
            0.10
        };

        let max_pitch_up = base_max_pitch_up.min(speed_limited_max_pitch);

        /*
            Descent authority is intentionally small.
            This prevents 2100 -> 1750 type drops.
        */
        let max_pitch_down = if altitude_error_ft < -300.0 {
            -0.09
        } else if altitude_error_ft < -120.0 {
            -0.065
        } else if altitude_error_ft < -40.0 {
            -0.040
        } else {
            -0.025
        };

        (max_pitch_down, max_pitch_up)
    }

    fn throttle_for_altitude(
        altitude_error_ft: f32,
        airspeed_kt: Option<f32>,
    ) -> f32 {
        if let Some(speed) = airspeed_kt {
            if speed < 70.0 {
                return 1.0;
            }
        }

        if altitude_error_ft > 120.0 {
            1.00
        } else if altitude_error_ft > 40.0 {
            0.86
        } else if altitude_error_ft > -80.0 {
            0.70
        } else if altitude_error_ft > -250.0 {
            0.62
        } else {
            0.56
        }
    }
}