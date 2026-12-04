# TODOs — PLC Schneider TM241CE40T

> See [README.md](README.md) for build/launch and
> [HOW_IT_WORKS.md](HOW_IT_WORKS.md) for the architecture/register map/why.

## To resume

> The `ros2_control` hardware interface for the Caddy AI2 PLC (Schneider
> M241 TM241CE40T, Modbus TCP) is implemented
> (`caddy_ai2_ros2_plc_schneider_tm241ce40t`, `hardware_interface::SystemInterface`,
> gpio `plc_io`), mirroring the GVL_MODBUS register map 1:1. It builds
> cleanly against ROS 2 Jazzy + libmodbus 3.1.10 (confirmed 2026-12-04, in
> a scratch colcon workspace, not yet inside the real project workspace
> or wired as a submodule of `robot/lowlevel`) and its xacro/URDF parses
> and passes `check_urdf` (confirmed 2026-12-04). It has **not** been run
> against the real PLC yet. Next step: bring it up read-only (state
> interfaces only, gpio controller inactive) against the real M241 before
> writing any command interface.
> Known hardware fact to keep in mind: the Interlock relay only physically
> releases at zero vehicle speed, regardless of how fast `Q_Interlock`/
> `interlock` drops — see HOW_IT_WORKS.md "Findings".

## Status

| Step | Status | Detail |
|---|---|---|
| PLC program (Machine Expert) | ✅ | near-final; `project_machine_expert/` |
| `PlcSchneiderHardware` (hardware_interface) | 🚧 | builds clean (2026-12-04), not run against the real PLC |
| `description/` xacro (ros2_control + urdf) | ✅ | `xacro` + `check_urdf` pass, now an automated pytest (`test/test_urdf_xacro.py`), confirmed 2026-12-04 |
| Automated unit tests (`test/test_modbus_conversions.cpp`) | ✅ | 8/8 gtest cases pass (2026-12-04) — pure conversion logic only, no PLC/Modbus involved |
| `bringup/` config + launch | 🚧 | written, not run (depends on the real PLC) |
| Build in a colcon workspace | ✅ | confirmed 2026-12-04 in a scratch workspace (ROS 2 Jazzy, libmodbus 3.1.10); not yet built inside the actual project workspace |
| Wired as a submodule of `robot/lowlevel` | ✅ | done 2026-12-04, tracking the repo's `main` branch |
| Bring-up against the real PLC | ❌ | not started |
| Integration with traction driver (`control_request`/`velocity`) | ❌ | blocked, Curtis traction driver port doesn't exist yet |

## Pending verification on real hardware

- 🔴 **URGENT — confirm `write_safe_defaults()` behavior on `on_deactivate`
  does not glitch the PLC's Auto_State mid-transition** (e.g. deactivating
  the hardware interface while `Auto_State = ST_AUTO` should cleanly drop
  to `ST_ENTERING_MANUAL` via `control_request=0`, not fault). `Pending`.
- Confirm `read()`/`write()` Modbus round-trip latency at the
  `update_rate: 50` Hz configured in `bringup/config/plc_schneider.yaml`
  does not starve the PLC's 20 ms MAST cycle or saturate the TCP link.
  `Pending`.
- Confirm the 16-bit heartbeat counter wrap (0→65535→0) is actually
  tolerated by `FB_HeartbeatWatchdog` on the real PLC across a wrap event
  (the ladder logic only compares `Counter <> Last_Counter`, which should
  be fine, but this has not been observed happening live). `Pending`.
- Confirm `plc_state` sign handling (`int16_t` reinterpret in `read()`) by
  actually observing `-1` (ST_OFF) and `5` (ST_AUTO_SELECTOR_FAULT) come
  through correctly over Modbus, not just `0..4`. `Pending`.

## Bring-up checklist on the real robot

**Safety precondition: do the first four steps with the key OUT or with
the vehicle's drive wheels raised/free — do not proceed to step 5 on the
ground.**

- [x] **Step 0 — environment prep.**
  `sudo apt-get install libmodbus-dev`, `colcon build --packages-select
  caddy_ai2_ros2_plc_schneider_tm241ce40t`, `source install/setup.bash`.
  Confirm the M241's embedded Modbus TCP server is enabled in Machine
  Expert and note its IP.
  - [x] Package builds cleanly (2026-12-04, scratch colcon workspace;
    only a harmless `-Wdeprecated-declarations` on `on_init`, see Lower-
    priority below).
  - [x] `ros2 pkg prefix caddy_ai2_ros2_plc_schneider_tm241ce40t` resolves
    (2026-12-04, scratch workspace).
  - [ ] Same, but built inside the actual project workspace / as a
    submodule of `robot/lowlevel` — not done yet.
  - [ ] PLC's IP noted and Modbus TCP server confirmed enabled — not done
    yet (needs the real M241).

- [x] **Step 1 — xacro sanity, no hardware needed.**
  `xacro description/urdf/plc_schneider.urdf.xacro ip_address:=<PLC IP>`
  - [x] Produces valid URDF/XML with no xacro errors (2026-12-04); also
    passes `check_urdf` (no kinematic chain beyond the `world` link, as
    expected for a package with no joints).

- [ ] **Step 2 — read-only connect.**
  `ros2 launch caddy_ai2_ros2_plc_schneider_tm241ce40t plc_schneider.launch.py
  ip_address:=<PLC IP>` with the gpio controller **not** activated.
  - [ ] `ros2_control_node` log shows `Connected to PLC Modbus server...`.
  - [ ] `ros2 control list_hardware_interfaces` shows all 4 state + 8
    command interfaces claimed, no `read()` errors in the log.
  - [ ] `plc_state` matches the PLC's actual key/selector position.

- [ ] **Step 3 — write all-zero, confirm no side effects.**
  Activate the gpio controller with every command at 0 (the interface's
  own `on_activate` already does this once).
  - [ ] `plc_state` stays in `ST_MANUAL` (or `ST_OFF`/`ST_AUTO_SELECTOR_FAULT`
    per physical key/selector state) — nothing jumps to AUTO.
  - [ ] `plc_heartbeat` is visibly incrementing on the PLC side (Machine
    Expert online watch on `MW_PLC_Heartbeat`) and `Heartbeat_Lost` never
    triggers while this node is running.

- [ ] **Step 4 — light/blinker requests (still MANUAL, harmless).**
  Write `req_hazard=1` from the PC: per the PLC program this is ignored
  outside `ST_AUTO`, so expect **no** change in MANUAL — this step only
  confirms the write path doesn't error, not that it does anything yet.
  - [ ] Write succeeds, no Modbus error, no unexpected lights.

- [ ] **Step 5 — first AUTO request (vehicle stationary, free to roll, key
  in, AUTO selector physically ON, operator at the physical E-Stop).**
  Write `control_request=1`, `velocity=0` continuously.
  - [ ] `plc_state` transitions `0 → 1 → 2` (`ST_ENTERING_AUTO → ST_AUTO`)
    within ~500 ms.
  - [ ] `interlock` state interface reads `1` once in `ST_AUTO`/`ST_MANUAL`
    without handbrake — remember this reflects the *commanded* value, not
    necessarily the relay (see HOW_IT_WORKS.md).
  - [ ] Dropping `control_request` to 0 returns `plc_state` to `0`
    (`ST_MANUAL`) within ~500 ms via `ST_ENTERING_MANUAL`.

- [ ] **Step 6 — heartbeat-loss fault path (still stationary).**
  Kill the ROS 2 node (or stop writing) while in `ST_AUTO`.
  - [ ] `plc_state` goes to `4` (`ST_AUTO_FAULT`) within 500 ms of the last
    write.
  - [ ] Confirm recovery requires the physical `IN_Reset_Btn` (PC-side
    `control_request` alone must NOT clear it) — this is deliberate PLC
    behavior, not a bug to "fix" from ROS 2.

If anything fails, check README.md's Troubleshooting first, and add any
new failure mode found there rather than only fixing it ad hoc.

## Lower-priority / deferred

- **Future proposal, not implemented**: expose `Q_Brake_Enable`/
  `Q_Brake_Dir`/`Q_Horn` as command interfaces once the PLC side actually
  implements the automatic brake/horn logic (currently dead output
  assignments in `MAIN`, per its own "pendiente de implementar" comment).
  Do not add these until the PLC program drives them for real.
- **Future proposal, not implemented**: a small supervisory ROS 2 node
  that gates "safe to approach the vehicle" on measured velocity ≈ 0
  rather than on the `interlock` state interface, given the relay-release
  delay finding in HOW_IT_WORKS.md.
- Package naming: this repo/package is named
  `caddy_ai2_ros2_plc_schneider_tm241ce40t`, while its sibling driver
  packages use `caddy_ai2_ros2_control_system_<name>_driver`. Left as-is
  per explicit decision during planning (2026-12-04) — revisit only if
  asked.
- `on_init` override uses the `hardware_interface::SystemInterface::on_init(const HardwareInfo&)`
  overload, deprecated in this ros2_control version in favor of
  `on_init(const HardwareComponentInterfaceParams &)`. Harmless warning,
  not an error, at the version installed (ros2_control 4.44.0 / Jazzy,
  confirmed 2026-12-04) — migrate when convenient, not urgent.
