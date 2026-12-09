# V3 Pi applications

These scripts adapt the previous-year Pi applications to the current V3 CAN
payloads. Firmware is maintained separately; this work changes no STM32 code.

Python 3.10+ (Raspberry Pi OS Bookworm ships 3.11). Install the pinned
dependencies once; all three scripts import the shared decoders in
`apis/can/python`, which need `python-can`. Only the inference loop needs
`msgpack`. No sibling repository is required at runtime.

```bash
python3 -m pip install -r src/pi/requirements.txt
python3 src/pi/pi_can_buffer.py can1
python3 src/pi/pi_imu_torque.py can1
# Existing automatic controller, when its model/server and hardware are ready:
python3 src/pi/pi_inference_loop.py can1 0.2 --dry-run
# Knee motors off: the knees need only their IMUs (see below):
python3 src/pi/pi_inference_loop.py can1 0.2 --imu-only left_knee,right_knee
# Bench data collection with joints missing or unreliable (see below):
python3 src/pi/pi_inference_loop.py can1 0.2 --allow-degraded
```

In the inference loop, `start` is refused until `reset` has been sent:
- since the script launched and since the last ESTOP, because latched boards
  ignore torque;
- since a joint with a motor last dropped out, because a board that reboots
  sets its joint's zero angle to wherever the leg is.

`reset` sets every motor's zero angle, so the pilot must be standing straight.

While running, the loop stops with `[LATCHED]` if a board's setpoint stays at
0 A while it is sent at least 1 Nm for 0.5 s.

Every stop of a live run sends zero torque to every joint about every 50 ms for
3 s, or until the next `start`. Quitting waits for it to finish. This is for a
board that reboots while its motor is pushing:
- It comes back not knowing it was pushing, so its 200 ms command timeout never
  runs. The zeros stop its motor once it is back on the bus.
- If it isn't back within 3 s, only the motor driver's own timeout is left, and
  nobody has measured that.

Only run one torque-producing Pi script at a time.

To put this code on the suit Pi and bring `can1` up at boot, use
[`deploy/`](deploy/README.md) instead of copying files by hand.

## Manual console

`pi_imu_torque.py` is the manual motor + V3 IMU bench console, brought over
from sensing-actuation's tested `joint-controller-spi/Scripts/motor_console.py`.
It does not need inference or a model. Keep `console_telemetry.py` beside it.

```bash
python3 src/pi/pi_imu_torque.py can1                        # CSV: src/pi/logs/motor_log_<UTC time>.csv
python3 src/pi/pi_imu_torque.py can1 --out bench_001.csv    # relative to the current directory; never overwrites
python3 src/pi/pi_imu_torque.py can1 --motor-map 4:107      # label only the motor on the bench
```

| Command | Purpose |
| --- | --- |
| `t 4 0.1` | Request a small torque on joint 4 |
| `t_all 0.1` / `tall 0.1` | Request torque on all four nodes |
| `tstop` | Clear active requests and attempt zero on all joints |
| `estop` | Broadcast latched software ESTOP and clear active requests |
| `m1`–`m4` | Latest motor status and age |
| `l1`–`l4`, `q1`–`q4` | Latest IMU pair or recent paired samples |
| `status`, `help`, `quit` / `exit` | Summary, command reference, stop and exit |

Active requests refresh every 50 ms while the prompt waits for input. Firmware
expires them after 200 ms without a valid Pi command. Requested torque is limited
to ±21.465 Nm (nominal 1.431 Nm/A × firmware clamp ±15 A,
`can_v3.FIRMWARE_CURRENT_LIMIT_A`); begin far below that limit.
A sent request does not confirm motor execution. Quit, EOF and Ctrl+C clear
requests and attempt zero on all joints; unlike last year's prompt they do not
broadcast ESTOP, so use `estop` when the boards must latch.

The CSV records one row per event: command, refresh, stop and send failures,
raw IDs/payloads, IMU sequences/axes, motor position/speed/phase-current/
temperature/fault, and missing/stale ages once per second. Missing feedback is
not manufactured as zero. Requests are logged even when a joint has no motor
feedback or label.

Three current columns record different quantities and are never merged:

| Column | Row | Meaning |
| --- | --- | --- |
| `requested_current_calc_a` | `command`, `refresh`, `stop`, `send_failed` | Calculated on the Pi: `requested_torque_nm` / `calc_kt_nm_per_a` (nominal 1.431 Nm/A) |
| `current_setpoint_a` | `current_setpoint` | STM32 requested current after conversion and its ±15 A clamp |
| `phase_current_a` | `feedback` | Phase current reported by the driver |

A `current_setpoint` row keeps the raw ID, payload, joint and receive time. A
setpoint is what the STM32 asked for, not proof that the driver applied it, and
none of these is DC supply current. A board built IMU-only, or running firmware
without the setpoint frame, logs requests without setpoints.

The console opens its own SocketCAN socket with receive filters for the IMU,
ESTOP, current-setpoint and selected motor-status IDs; live use requires Linux.

## Inference CSV currents

`pi_inference_loop.py` still writes a `src/pi/logs/inference_<UTC>.csv` snapshot
every 200 ms. Existing columns keep their order and meaning; these follow
`last_fault`, per joint in `left_hip`, `left_knee`, `right_hip`, `right_knee` order:

| Column | Meaning |
| --- | --- |
| `current_calc_kt_nm_per_a` | Nominal 1.431 Nm/A used by the calculated column |
| `<joint>_raw_pred_current_calc_a` | Raw model prediction (`*_raw`) / 1.431; blank when inference failed |
| `<joint>_current_setpoint_a` | Latest STM32 setpoint, named as in the joint-controller README |
| `<joint>_current_setpoint_age_s` | Age of that setpoint; it grows when the 100 Hz frame stops |
| `degraded_joints` | With `--allow-degraded`: `joint: reason` for each zero-filled joint that cycle; blank otherwise |

Raw predictions are logged even when hips are gated or dry-run is on; `*_nm`
remains the processed request and `dry_run` shows whether it was transmitted.
Missing values stay blank rather than zero, and setpoints never mark motor
feedback or IMUs fresh. Compare `<joint>_current_setpoint_a` with
`<joint>_motor_phase_current_a`; neither is DC supply current.

### Degraded bench runs

By default a missing or stale IMU or encoder stops the loop and sends zero
torque to every joint, without ESTOP. A motor reporting an error still
broadcasts ESTOP. This is the behaviour for real tests: a missing input is
never zero-filled while torque is sent.

`--imu-only left_knee,right_knee` is for joints whose motors are off on
purpose. Those joints need a live IMU but no encoder; their angle is always
zero-filled and they always get zero torque. If any joint's IMU goes stale, the
loop stops as above. If only `--imu-only` joints dropped out, `start` works
again without a `reset`.

`--allow-degraded` is for bench data collection while parts are not working,
never with a pilot; the loop prints a warning when it runs with torque on:
- The loop starts once any joint has a full window and keeps running.
- Missing or stale joints have their model input zero-filled, as in dry-run.
  While any input is zero-filled, every joint receives zero torque.
- A joint whose IMU streams but whose motor is absent (e.g. knees without
  motors) keeps its real IMU data; only its angle is zero-filled, and
  `<joint>_enc_rad` stays blank. It still receives zero torque.
- Each row's `degraded_joints` says which joints and why, so these rows can be
  filtered out later.
- A recovered joint resumes after a fresh 1.87 s window, and smoothing
  restarts on every joint. If no joint has a window, inference pauses and all torque is zero.
- A received ESTOP, repeated inference failures and CAN send failures still
  stop the loop.

## Current CAN contract

IMU IDs also match the folder’s `can.png` and the working
`pcb-imu-canbus` SPI baseline. Matches sensing-actuation PR #4 at `05b60dbe30a4c72d468401b182a04210aab36d83`:

- CAN is 1 Mbit/s, configured on the Pi before starting the script.
- IMU accel IDs `190/1A0/1B0/1C0`, gyro `210/220/230/240`: standard DLC 8,
  little-endian `<Hhhh` sequence + raw XYZ. Pair by node and sequence.
- Raw accel ×0.000488 gives g; gyro ×0.070 gives degrees/s. The existing model
  input uses m/s² and rad/s. Nominal IMU rate is 417 Hz.
- Default motor status IDs `110/120/130/140`: standard DLC 8, `<hhhbB`,
  position /10 degrees, speed ×10 ERPM, phase current /100 A, temperature, fault.
  The existing `can_motor.parse_motor_status` decoder is reused.
- Optional direct feedback is extended `(0x29 << 8) | driver`, big-endian fields.
  The earlier PR revision's `0x09` has been replaced by `0x29` in the latest PR.
- Torque IDs `081`–`084`: signed int16 little-endian Nm ×1000. ESTOP is `000`.
  PR command expiry is 200 ms; its local motor refresh is 50 ms.
- Current setpoint IDs `310/320/330/340` (type `0x6`, from
  [PR #13](https://github.com/macexo/exoskeleton-embedded/pull/13)): standard DLC 4,
  signed int32 little-endian mA, e.g. +5 A is `88 13 00 00`. Sent at 100 Hz,
  including zero while idle; `can_v3.decode_current_setpoint` is the shared decoder.

Each board's firmware selects its motor: `JOINT_MOTOR_ID` defaults by `NODE_ID`
in the joint-controller (`BOARD_JOINT_MOTOR_ID` in sensing's joint-controller-spi),
and a board built with 0 is IMU-only.

| Joint | Node | Firmware default driver |
| --- | --- | --- |
| Left hip | 1 | 104 |
| Right hip | 2 | 105 |
| Left knee | 3 | 106 |
| Right knee | 4 | 107 |

The Pi's `--motor-map` (default `1:104,2:105,3:106,4:107`, from
`can_v3.DEFAULT_MOTOR_MAP`) only labels feedback and, in direct mode, selects
which driver IDs are accepted. It does not configure or enable motors. Verify
physical assignments before using all-joint commands.

V3 gyro frames contain no encoder position. Position comes from motor status;
missing/stale feedback must not be treated as a real zero. Model shape, ordering,
resampling, signs, smoothing and controls are retained from the previous script.

No hardware testing is claimed. Confirm motor mapping, direction, raw feedback,
stop/expiry and IMU continuity on the unloaded bench before using automatic control.

## Bench check

Use an unloaded, secured motor with a second person at the physical power cutoff.
Start with zero torque, confirm IMU and motor status, then exercise small positive
and negative requests on one joint. Check targeting, `tstop`, latched ESTOP and
command expiry. Add motors one at a time, then test all-joint requests.

Capture the bus alongside the console (`candump -L can1 > bench_raw.log`) and
confirm IMU continuity/rate/loss while motors are commanded, using `status` or
`pi_can_buffer.py`, and agreement between raw frames and the CSV.

## Receive checks

If commands send but telemetry is missing, first check `candump -n 20 can1`
on the same interface. `pi_can_buffer.py` and `pi_inference_loop.py` use
`python-can`'s default receive-all filter. The manual console uses explicit
SocketCAN filters and keeps the fix from
[sensing-actuation PR #6](https://github.com/macexo/exoskeleton-sensing-actuation/pull/6):
keep `CAN_ERR_FLAG` out of data-frame masks, because Linux interprets that bit
as an error-only subscription.

With fresh IMUs but missing motors, check for forwarded status IDs `110`–`140`.
An absent driver-ID label does not block forwarded status; `--motor-map` assigns
labels and selects drivers in optional direct mode. Verify the actual firmware
assignment before changing it. A sent torque/current frame does not confirm a
motor reply or execution.
