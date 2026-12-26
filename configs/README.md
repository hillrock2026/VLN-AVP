# configs/

Configuration for VLN-AVP. Scenario and evidence configs use their own
schemas; the AB-03-06 automated experiment config uses
`vln.experiment.config.v1` and references an existing `ParkingScenario`
instead of duplicating target identity or the ego spawn. See
`ab03_06_w7_yaw90.json`.

Planned contents (added when the corresponding module lands):

- Pipeline configuration: observation cadence, task step limits, timeouts.
- Kernel-client configuration: how the Intelligence side reaches the Kernel
  authorization boundary (integration mechanism is a Phase-2 decision).
- Model-adapter configuration: ZDTaichu5.0-9B endpoint / weights location,
  referenced by path or URL only.

Rules:

- No secrets, tokens, endpoints, or model weights are committed here. Use
  environment variables or an external secret store (see `.gitignore`).
- Configuration must not encode physical execution parameters (motor, joint,
  velocity, torque). Those belong to the Capability layer, below the Kernel.
