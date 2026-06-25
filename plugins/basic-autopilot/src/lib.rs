use simengine::plugin_api::{Simulation, SimulationContext};
use simengine::simengine_plugin;

mod altitude;
mod filters;
mod heading;
mod math;

use altitude::{AltitudeController, AltitudeInput};
use heading::{HeadingController, HeadingInput};

struct BasicAutopilot {
    ctx: SimulationContext,

    target_altitude_ft: f32,
    target_heading_deg: f32,

    altitude_controller: AltitudeController,
    heading_controller: HeadingController,

    has_entered_running: bool,
}

impl Simulation for BasicAutopilot {
    fn create(ctx: SimulationContext, _config_json: &str) -> Self {
        ctx.info("basic-autopilot created");
        ctx.set_state("_READY");

        Self {
            ctx,

            target_altitude_ft: 2000.0,
            target_heading_deg: 90.0,

            altitude_controller: AltitudeController::new(),
            heading_controller: HeadingController::new(),

            has_entered_running: false,
        }
    }

    fn step(&mut self, dt_seconds: f64) {
        if !self.has_entered_running {
            self.ctx.set_state("_RUNNING");
            self.has_entered_running = true;
        }

        let dt = dt_seconds as f32;

        if dt <= 0.0 {
            self.ctx.info("invalid non-positive dt_seconds");
            self.ctx.set_state("_ERROR");
            return;
        }

        let Some(altitude_ft) = self.ctx.get_input_f32("altitude_ft") else {
            self.ctx.info("waiting for altitude_ft input");
            return;
        };

        let Some(heading_deg) = self.ctx.get_input_f32("heading_deg") else {
            self.ctx.info("waiting for heading_deg input");
            return;
        };

        let Some(roll_deg) = self.ctx.get_input_f32("roll_deg") else {
            self.ctx.info("waiting for roll_deg input");
            return;
        };

        /*
            Optional inputs.

            If your sim provides these, the controller becomes better.
            If not, it still works using altitude-derived vertical speed.
        */
        let vertical_speed_fpm = self.ctx.get_input_f32("vertical_speed_fpm");
        let airspeed_kt = self.ctx.get_input_f32("airspeed_kt");

        let altitude_output = self.altitude_controller.update(
            AltitudeInput {
                altitude_ft,
                target_altitude_ft: self.target_altitude_ft,
                vertical_speed_fpm,
                airspeed_kt,
            },
            dt,
        );

        let heading_output = self.heading_controller.update(
            HeadingInput {
                heading_deg,
                target_heading_deg: self.target_heading_deg,
                roll_deg,
            },
            dt,
        );

        self.ctx.info(format!(
            "altitude={} target={} error={} vs={} target_vs={} pitch={} throttle={} roll={}",
            altitude_ft,
            self.target_altitude_ft,
            altitude_output.altitude_error_ft,
            altitude_output.vertical_speed_fpm,
            altitude_output.target_vertical_speed_fpm,
            altitude_output.yoke_pitch_ratio,
            altitude_output.throttle_ratio,
            heading_output.yoke_roll_ratio,
        ));

        self.ctx
            .set_output_f32("yoke_pitch_ratio", altitude_output.yoke_pitch_ratio);
        self.ctx
            .set_output_f32("yoke_roll_ratio", heading_output.yoke_roll_ratio);
        self.ctx
            .set_output_f32("throttle_ratio", altitude_output.throttle_ratio);
    }

    fn destroy(&mut self) {
        self.ctx.set_output_f32("yoke_pitch_ratio", 0.0);
        self.ctx.set_output_f32("yoke_roll_ratio", 0.0);
        self.ctx.set_output_f32("throttle_ratio", 0.0);
        self.ctx.info("basic-autopilot destroyed");
    }
}

simengine_plugin!(BasicAutopilot);