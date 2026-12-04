# Caddy AI2 ROS 2 — PLC Schneider TM241CE40T

`ros2_control` hardware interface for the Caddy AI2 body/safety PLC: a
Schneider Electric M241 (TM241CE40T), programmed in Machine Expert Basic,
reached over Modbus TCP. The PLC owns the vehicle's MANUAL/AUTO mode
arbitration, E-Stop, lights/blinkers and the Interlock signal to the Curtis
traction driver; this package lets the PC side read its state and drive it
over the Modbus ICD instead of talking to the PLC program directly.

> See [HOW_IT_WORKS.md](HOW_IT_WORKS.md) for the architecture, the register
> map and why things are done this way, and [TODOs.md](TODOs.md) for current
> status and the pending bring-up checklist.

## Layers

| Layer | Status |
|---|---|
| PLC program (Machine Expert Basic, `project_machine_expert/`) | ✅ near-final, see its own revision history |
| `caddy_ai2_ros2_plc_schneider_tm241ce40t` hardware interface (this package) | 🚧 implemented, **not yet bench/hardware tested** |
| Integration with the traction/steering stack (`control_request`, `velocity`) | 🚧 blocked on the Curtis traction driver port |

## Installation

```bash
sudo apt-get install libmodbus-dev
colcon build --packages-select caddy_ai2_ros2_plc_schneider_tm241ce40t
source install/setup.bash
```

## Running the automated tests

No PLC or Modbus link needed — these only cover the register-encoding
logic and the xacro/URDF, not the PLC's own behavior (that part is the
manual, hardware-gated checklist in TODOs.md):

```bash
colcon build --packages-select caddy_ai2_ros2_plc_schneider_tm241ce40t --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select caddy_ai2_ros2_plc_schneider_tm241ce40t
colcon test-result --verbose
```

## PLC-side setup

1. Load `project_machine_expert/PLC_Machine_Expert_Basic_Caddy_AI2.project`
   into Machine Expert Basic, download it to the M241, and make sure the
   embedded Modbus TCP server is enabled (Device Edition / Modbus server
   properties in Machine Expert) listening on port 502.
2. Note the PLC's IP address on the Caddy AI2 network — it is passed as the
   `ip_address` hardware parameter.

## Safety-first smoke test

**Before writing any command interface**, bring the hardware interface up
read-only:

1. Launch with the gpio controller `--inactive` (do not spawn it active) or
   simply don't call `switch_controller` yet.
2. `ros2 control list_hardware_interfaces` — confirm the interface claims
   and that `read()` is not erroring in the `ros2_control_node` log.
3. Read `plc_state` and confirm it reflects reality: `-1` with the key out,
   `0` (MANUAL) with the key in and the AUTO selector off.
4. Only after that, activate the gpio controller and start writing
   `heartbeat`-adjacent commands (see below) — never write `control_request`
   = 1 without first confirming `velocity` is being written as 0 on every
   cycle (see HOW_IT_WORKS.md, "Interfaces summary").

## Bring-up with `ros2_control`

```bash
ros2 launch caddy_ai2_ros2_plc_schneider_tm241ce40t plc_schneider.launch.py \
  ip_address:=192.168.1.10
```

This starts in a **fail-safe state**: on activation every command interface
is set to 0 and written once (`control_request=0`, `velocity=0`, all
light/blinker/hazard requests=0) before the loop starts — the PLC stays in
MANUAL and nothing autonomous happens until the PC explicitly asks for
control.

To request AUTO from the PC side (vehicle must already be stationary and
the AUTO selector must be on at the PLC, see `HOW_IT_WORKS.md` state
machine):

```bash
ros2 topic pub /plc_schneider_gpio_controller/commands control_msgs/msg/DynamicInterfaceGroupValues \
  "{interface_groups: [plc_io], interface_values: [{interface_names: [control_request, velocity], values: [1.0, 0.0]}]}"
```

(Exact topic/message depends on the `gpio_controllers` version installed —
confirm with `ros2 control list_controllers` / `ros2 topic info`.)

## Monitoring

```bash
ros2 control list_hardware_interfaces
ros2 topic echo /plc_schneider_gpio_controller/state   # or the equivalent state topic
```

`plc_state` values: `-1` OFF, `0` MANUAL, `1` ENTERING_AUTO, `2` AUTO,
`3` ENTERING_MANUAL, `4` AUTO_FAULT, `5` AUTO_SELECTOR_FAULT.

## Troubleshooting

- **`plc_state` stuck at `4` (AUTO_FAULT) and won't leave**: the PLC's
  heartbeat watchdog tripped (`Heartbeat_Lost`). This hardware interface
  increments the heartbeat register automatically on every `write()` call —
  if it's stuck, `ros2_control_node`'s control loop itself has stalled or
  the hardware interface was deactivated without calling `write()` again.
  Recovery requires `IN_Reset_Btn` at the PLC (physical button), not
  anything from the PC side — see HOW_IT_WORKS.md, state machine.
- **`plc_state` stuck at `5` (AUTO_SELECTOR_FAULT)**: the AUTO selector was
  already ON when the key was turned/the PLC booted. Turn the selector OFF
  at the PLC to clear it; this one is not resettable from the PC or via
  `IN_Reset_Btn` by design.
- **Interlock drops instantly on the `interlock` state interface but the
  vehicle keeps rolling for a moment**: expected — `interlock` reflects
  what the PLC *commands* (`Q_Interlock`), not the physical relay. See
  HOW_IT_WORKS.md, "Findings confirmed on real hardware" — the relay only
  releases once the vehicle reaches zero speed, independently of the PLC.
  Do not use the `interlock` state interface as proof the drivetrain is
  actually disengaged.
- **`on_activate` fails with a Modbus connect error**: check the PLC's IP,
  that the embedded Modbus TCP server is enabled in Machine Expert, and
  that nothing else (Machine Expert itself, a previous `ros2_control_node`)
  is holding the TCP connection.

## License

CC-BY-4.0, see the repository root.
