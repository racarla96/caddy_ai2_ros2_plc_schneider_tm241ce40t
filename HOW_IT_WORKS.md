# How it works — PLC Schneider TM241CE40T

> See [README.md](README.md) for build/launch instructions and
> [TODOs.md](TODOs.md) for current status and the pending bring-up
> checklist.

## Context: where this comes from

The PLC program lives in `project_machine_expert/` as a Machine Expert
Basic project (PLCopen XML export:
`PLC_Machine_Expert_Basic_Caddy_AI2-Application.xml`), authored and
maintained independently of ROS 2 — it is the **source of truth** for the
Modbus ICD and the mode-arbitration logic. This package is a thin
`ros2_control` hardware interface on top of it; it does not reimplement any
of the PLC's logic, it only mirrors the register map it already exposes.

Nothing here is ported from a previous ROS 1 node or another vendor SDK —
this is the first ROS 2-side integration of this PLC.

## Architecture

```
ros2_control_node
  └─ caddy_ai2_ros2_plc_schneider_tm241ce40t::PlcSchneiderHardware
       (hardware_interface::SystemInterface, gpio "plc_io")
       └─ libmodbus (TCP) ──────────────────► M241 TM241CE40T
                                                 embedded Modbus TCP server
                                                 (GVL_MODBUS, regs 0-12)
                                                 │
                                                 ▼
                                               MAIN program (20 ms MAST)
                                               Auto_State machine, FB_Blinker,
                                               FB_Indicators, FB_HeartbeatWatchdog
                                                 │
                                                 ▼
                                               GVL_IO (%IX/%QX physical I/O:
                                               lights, blinkers, key, E-Stop,
                                               handbrake, Interlock relay...)
```

`gpio_controllers/GpioCommandController` (or any other controller claiming
the `plc_io` gpio's interfaces) sits above the hardware interface; see
`bringup/config/plc_schneider.yaml`.

## Protocol: the Modbus ICD (GVL_MODBUS)

All registers are `%MW` (holding registers), 0-based, read/written as a
single Modbus transaction each way. Conceptually-boolean fields travel as
`INT` (0 = FALSE, anything else = TRUE) because a `BOOL` cannot be
localized at `%MW` in IEC 61131-3 on the M241 — only `%MX`/bit, and the PC
side already standardized on holding registers only (no mixing with
coils).

| Reg | Direction | ROS 2 interface | PLC variable | Notes |
|---|---|---|---|---|
| 0 | PC→PLC | *(internal, not exposed)* | `MB_IN_Heartbeat_Counter` | incremented once per `write()` call by this hardware interface itself |
| 1 | PC→PLC | `control_request` (command) | `MW_IN_Control_Request` | 0/≠0 |
| 2 | PC→PLC | `velocity` (command) | `MW_IN_Velocity` | mm/s, signed; **must be written as 0 until the Curtis traction driver is integrated** (PLC-side comment, not yet consumed meaningfully) |
| 3 | PC→PLC | `req_low_light` (command) | `MW_IN_Req_LowLight` | only applied by the PLC while `Auto_State = ST_AUTO` |
| 4 | PC→PLC | `req_high_light` (command) | `MW_IN_Req_HighLight` | idem |
| 5 | PC→PLC | `req_position` (command) | `MW_IN_Req_Position` | idem |
| 6 | PC→PLC | `req_hazard` (command) | `MW_IN_Req_Hazard` | idem; never overrides the E-Stop hazard |
| 7 | PC→PLC | `req_blinker_l` (command) | `MW_IN_Req_BlinkerL` | idem |
| 8 | PC→PLC | `req_blinker_r` (command) | `MW_IN_Req_BlinkerR` | idem |
| 9 | PLC→PC | `plc_heartbeat` (state) | `MW_PLC_Heartbeat` | PLC's own free-running counter, diagnostic only |
| 10 | PLC→PC | `plc_state` (state) | `MW_PLC_State` | signed, mirrors `Auto_State` (see state machine below) |
| 11 | PLC→PC | `interlock` (state) | `MW_PLC_Interlock` | mirrors the *commanded* `Q_Interlock`, **not** the physical relay — see Findings |
| 12 | PLC→PC | `estop_active` (state) | `MW_PLC_EStop_Active` | 1 while the E-Stop mushroom is pressed |

Writes go out as one `modbus_write_registers(0, 9, ...)` call (registers
0-8); reads come in as one `modbus_read_registers(9, 4, ...)` call
(registers 9-12). This mirrors how the PLC program itself treats each
block, and keeps the two directions independent so a read error on one
`read()` cycle doesn't block the next `write()`.

## Findings confirmed on real hardware (Caddy AI2)

- **Confirmed on real hardware (2026-12-04), reported by the user from
  direct experimentation**: pressing the E-Stop mushroom in MANUAL mode
  while the vehicle is rolling drops `Q_Interlock` (and therefore the
  `interlock` state interface, via `MW_PLC_Interlock`) immediately — but
  the external relay that `Q_Interlock` drives (audibly clicking when it
  engages/disengages) does **not** release until the vehicle's actual
  speed reaches zero. This happens independently of the PLC program (the
  M241 has already commanded the output low); the delay lives downstream,
  most likely inside the Curtis traction driver's own interlock-release
  logic or the relay/contactor stage itself, not in anything this ROS 2
  package or the PLC ladder logic controls.
  **Consequence**: do not treat the `interlock` state interface, or
  `Q_Interlock` on the PLC side, as proof the drivetrain is physically
  disengaged at any given instant — it only reflects what was *commanded*.
  A supervisory node that needs to know the vehicle is actually safe to
  approach must gate on measured velocity ≈ 0, not on `interlock`.

## State machine (`Auto_State`, `MAIN` program)

```
            key out                          key in, AUTO selector already ON
  ┌──────────────┐  key in, selector OFF   ┌────────────────────────┐
  │   ST_OFF(-1) │ ───────────────────────►│          ...            │
  └──────────────┘                         └────────────────────────┘
          ▲                                           │
          │ key out (any state)                       ▼
          │                              ┌────────────────────────────┐
          │                              │ ST_AUTO_SELECTOR_FAULT (5)  │◄─ selector ON at key-in
          │                              │ exits only when selector=OFF│   (not resettable via IN_Reset_Btn)
          │                              └──────────────┬─────────────┘
          │                                              │ selector OFF
          │              ┌───────────────────────────────▼──┐
          └──────────────┤            ST_MANUAL (0)          │
                          │ Interlock = NOT handbrake         │
                          └───────────────┬────────────────┬─┘
                     AUTO btn, !heartbeat_lost,             │ IN_Reset_Btn
                     !handbrake, !fwd, !rev                 │ (from AUTO_FAULT)
                                 │                           │
                                 ▼                           │
                 ┌───────────────────────────┐   ┌──────────┴─────────┐
                 │  ST_ENTERING_AUTO (1)      │   │  ST_AUTO_FAULT (4)  │
                 │  500 ms settle timer,      │   │  Interlock = FALSE  │
                 │  needs control_request &   │◄──┤  (heartbeat lost    │
                 │  |velocity| <= threshold   │   │   while in AUTO)    │
                 └──────────────┬─────────────┘   └─────────────────────┘
                                 │ timer done & conditions met
                                 ▼
                 ┌───────────────────────────┐
                 │        ST_AUTO (2)         │── heartbeat_lost ──► ST_AUTO_FAULT (4)
                 │ Interlock = NOT handbrake  │
                 └──────────────┬─────────────┘
                     !AUTO_btn OR !control_request
                                 ▼
                 ┌───────────────────────────┐
                 │  ST_ENTERING_MANUAL (3)    │── 500 ms timer ──► ST_MANUAL (0)
                 └────────────────────────────┘
```

Notes:
- The heartbeat watchdog (`FB_HeartbeatWatchdog`, 500 ms timeout) only runs
  while the key is in and the E-Stop is not pressed; losing it from
  `ST_AUTO` or `ST_ENTERING_AUTO` forces `ST_AUTO_FAULT`, recoverable only
  via the physical `IN_Reset_Btn`.
- `ST_AUTO_SELECTOR_FAULT` exists specifically for "selector already ON
  when the key went in" and is **not** clearable by `IN_Reset_Btn` — only
  by cycling the selector to OFF. This is deliberate (ladder logic
  comment: "selector ya en ON al arrancar/meter llave").

## Design decisions in this `ros2_control` layer

- **`gpio`, not `joint`**: there is no actuation with position/velocity/
  effort semantics here — every PC↔PLC exchange is either a mode-arbitration
  flag, a light/blinker request, or a status word. This matches the sibling
  `caddy_ai2_ros2_control_system_phoenix_contact_il_eth_bk_di8_do4_2tx-pac`
  package, which is the same shape of problem (digital I/O block over
  Modbus TCP).
- **Heartbeat is internal, not a command interface**: exposing
  `MB_IN_Heartbeat_Counter` as a `command_interface` would require every
  controller using this hardware to remember to increment it every cycle —
  forgetting it is indistinguishable from a real watchdog trip. Since the
  only thing the PLC checks is "did this register change since the last
  MAST cycle", and `write()` already runs once per `ros2_control_node`
  control-loop iteration, incrementing it inside `write()` makes the
  hardware interface's own liveness *be* the heartbeat, with no additional
  failure mode to get wrong from the controller side.
- **Fail-safe defaults on activate/deactivate**: `on_activate` zeroes and
  writes every command register once before the control loop starts;
  `on_deactivate` does the same (best-effort) before closing the Modbus
  connection. This guarantees the PLC never holds a stale AUTO-only light
  request, or `control_request=1`, from a previous session.
- **Single read / single write transaction**: the PLC program itself
  treats `GVL_MODBUS` as two contiguous blocks (0-8 PC→PLC, 9-12 PLC→PC);
  reading/writing each in one Modbus call avoids any torn/partial update
  mid-MAST-cycle and keeps the hardware interface's `read()`/`write()`
  cost to exactly one TCP round-trip each.
- **`velocity` and `control_request` are plumbed through but not yet
  meaningfully driven**: see TODOs.md — this depends on the Curtis
  traction driver port, which doesn't exist yet. Until then any controller
  using this interface must write `velocity = 0.0` on every cycle (per the
  PLC-side comment) and should not set `control_request = 1` for anything
  beyond interface-level testing.
- **Conversions split into `modbus_conversions.hpp`, header-only, no
  `libmodbus`/`hardware_interface` includes**: `clamp_to_int16` (used for
  `velocity`), `bool_command_to_register` (used for every other command)
  and `signed_register_to_double` (used for `plc_state`) are the only
  nontrivial logic in this package. Keeping them free of the Modbus/
  ros2_control types lets `test/test_modbus_conversions.cpp` exercise
  every edge case (int16 saturation, the 0/nonzero bool convention, the
  negative `plc_state` bit-pattern reinterpretation) as a plain gtest,
  with no PLC, no Modbus link and no `controller_manager` — see
  TODOs.md, these 8 cases pass as of 2026-12-04.

## Interfaces summary

```
gpio "plc_io":
  command_interface  control_request   [0.0 / 1.0]           -- mode request
  command_interface  velocity          [mm/s, signed, int16]  -- MUST be 0.0 until Curtis driver exists
  command_interface  req_low_light     [0.0 / 1.0]            -- AUTO-only, ignored in MANUAL
  command_interface  req_high_light    [0.0 / 1.0]            -- idem
  command_interface  req_position      [0.0 / 1.0]            -- idem
  command_interface  req_hazard        [0.0 / 1.0]            -- idem, never overrides E-Stop hazard
  command_interface  req_blinker_l     [0.0 / 1.0]            -- idem
  command_interface  req_blinker_r     [0.0 / 1.0]            -- idem
  state_interface    plc_heartbeat     [uint16, wraps]        -- diagnostic only
  state_interface    plc_state         [-1..5, signed]        -- see state machine
  state_interface    interlock         [0.0 / 1.0]            -- COMMANDED value, not physical relay (see Findings)
  state_interface    estop_active      [0.0 / 1.0]
```

Units note: `velocity` is mm/s on the wire as a signed 16-bit integer
(`int16_t` range ±32767 mm/s, far beyond the vehicle's real range) — no
scaling is applied in this hardware interface; the register value IS the
mm/s value, truncated to an integer. `plc_heartbeat` is read as an
unsigned 16-bit counter and will wrap at 65535; this is expected and
harmless, it is diagnostic-only on the ROS 2 side (the PLC does its own
change-detection, not a magnitude check).

## Open investigations

- **Why does the Interlock relay only release at zero speed?** Not
  investigated beyond the observation above — no Curtis driver
  documentation has been consulted yet to confirm whether this is a
  documented safety feature of the Curtis controller or an artifact of how
  the relay/contactor is wired. `Pending`.
- **Brake actuator and horn** (`Q_Brake_Enable`, `Q_Brake_Dir`, `Q_Horn`):
  declared in `GVL_IO` and wired into `MAIN`'s output assignment, but the
  PLC-side logic that would drive them is explicitly "pendiente de
  implementar" (comment in `MAIN`). No ROS 2 interface is defined for them
  in this package yet — add one only once the PLC side actually drives
  them, otherwise it would silently always read/write to nothing.

## File map

Everything in this package is new — there is no previous ROS 2 integration
of this PLC to diff against. `project_machine_expert/` is untouched PLC
source (not ROS 2 code) and is the authority for anything this package
claims about the register map or state machine.
