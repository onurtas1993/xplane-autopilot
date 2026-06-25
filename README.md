# X-Plane Autopilot

Rust SimEngine plugins for a simple X-Plane autopilot loop.

The project is split into small plugins that read aircraft state from X-Plane,
run a basic altitude/heading controller, write control outputs back to X-Plane,
and check that X-Plane is running.

## Plugins

- `xplane-datarefs-reader` reads X-Plane RREF datarefs over UDP and publishes:
  `altitude_ft`, `heading_deg`, `roll_deg`, `pitch_deg`, `airspeed_kt`,
  `vertical_speed_fpm`.
- `basic-autopilot` consumes aircraft state and publishes:
  `yoke_pitch_ratio`, `yoke_roll_ratio`, `throttle_ratio`.
- `xplane-datarefs-sender` sends autopilot outputs back to X-Plane as DREF
  commands.
- `xplane-health-check` verifies that `X-Plane.exe` is running.

## Build

```powershell
cargo build --release
```

Each plugin is built as a dynamic library from the workspace members under
`plugins/`.

## Runtime Setup

The X-Plane integration uses UDP, not TCP.

The GitHub release includes a two-machine setup for running this on the same PC with two SimEngine instances:

- `machine1`: SimEngine instance running `xplane-datarefs-reader`,
  `xplane-datarefs-sender`, and `xplane-health-check`.
- `machine2`: another SimEngine instance on the same PC running
  `basic-autopilot`.

Data flow:

```text
X-Plane -> reader -> basic-autopilot -> sender -> X-Plane
```
