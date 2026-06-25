use simengine::plugin_api::{Simulation, SimulationContext};
use simengine::simengine_plugin;

use std::process::Command;

const XPLANE_PROCESS_NAME: &str = "X-Plane.exe";

struct XplaneHealthCheck {
    ctx: SimulationContext,
}

impl XplaneHealthCheck {
    fn is_xplane_running() -> std::io::Result<bool> {
        let output = Command::new("tasklist")
            .args(["/FI", &format!("IMAGENAME eq {}", XPLANE_PROCESS_NAME), "/NH"])
            .output()?;

        let stdout = String::from_utf8_lossy(&output.stdout);
        Ok(stdout
            .to_ascii_lowercase()
            .contains(&XPLANE_PROCESS_NAME.to_ascii_lowercase()))
    }
}

impl Simulation for XplaneHealthCheck {
    fn create(ctx: SimulationContext, _config_json: &str) -> Self {
        ctx.info(format!(
            "xplane-health-check created: checking for process {}",
            XPLANE_PROCESS_NAME
        ));

        match Self::is_xplane_running() {
            Ok(true) => {
                ctx.info("X-Plane process is running");
                ctx.set_state("_READY");
            }
            Ok(false) => {
                ctx.info("X-Plane process is not running");
                ctx.set_state("_ERROR");
            }
            Err(err) => {
                ctx.info(format!("failed to check X-Plane process: {err}"));
                ctx.set_state("_ERROR");
            }
        }

        Self { ctx }
    }

    fn step(&mut self, _dt_seconds: f64) {}

    fn destroy(&mut self) {
        self.ctx.info("xplane-health-check destroyed");
    }
}

simengine_plugin!(XplaneHealthCheck);