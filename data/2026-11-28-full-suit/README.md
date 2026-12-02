# Full-Suit Test Logs (November 28, 2026)

CSV logs captured by `src/pi/pi_inference_loop.py` on the Raspberry Pi during our Nov 28, 2026 full-suit walking tests (hip motors enabled, knee motors disabled via `--allow-degraded`).

## File Naming Convention

Files follow the pattern:

```text
test_<NUMBER>_<ASSISTSCALE>[_<NOTE>].csv
```

- **`NUMBER`**: Sequential run number from the session (`1` through `8`).
- **`ASSISTSCALE`**: Nominal assistance percentage target for the run (e.g., `40` = 40%, `75` = 75%, `90` = 90%).
- **`NOTE`** *(optional)*: Extra session tag:
  - `_video`: Run recorded on video.
  - `_INA`: Electrical logged external INA DC current alongside this run (note: INA readings were recorded on a separate device and are not columns inside these CSVs).

> **Important:** Always use the `assist_scale` and `clamp_nm` columns inside each CSV as the source of truth. A couple of filenames reflect what was planned rather than what was active during the run (`test_1_20.csv` and `test_3_40.csv` both logged `assist_scale = 0.5`).

### Summary of Included Runs

| File | Total / Active Rows | Duration | Logged `assist_scale` | Logged `clamp_nm` | Notes |
| --- | --- | --- | --- | --- | --- |
| `test_1_20.csv` | 180 / 160 | 35.8 s | `0.5` | `7.0` | Nonzero torque targets, but STM32 setpoints and phase currents stayed `0 A` (suspected e-stop latch prior to reset). |
| `test_2_50.csv` | 236 / 135 | 47.0 s | `0.5` | `7.0` | First actuated hip walking run (`+/- 5 A` / `7.0 Nm` cap). |
| `test_3_40.csv` | 180 / 98 | 35.8 s | `0.5` | `21.465` | Raised clamp (`+/- 15 A` / `21.465 Nm`). |
| `test_4_75.csv` | 124 / 73 | 24.6 s | `0.75` | `21.465` | 75% assistance walking run. |
| `test_5_90.csv` | 130 / 81 | 25.8 s | `0.9` | `21.465` | 90% assistance walking run. |
| `test_6_90_video.csv` | 220 / 155 | 43.8 s | `0.9` | `21.465` | 90% assistance run recorded on video. |
| `test_7_40_INA.csv` | 200 / 141 | 39.8 s | `0.4` | `21.465` | 40% assistance run with external INA logging. |
| `test_8_40_INA.csv` | 178 / 114 | 35.4 s | `0.4` | `21.465` | Second 40% assistance run with external INA logging. |

---

## CSV Format & Sampling Notes

- **Snapshot rate:** 1 row every **200 ms (5 Hz)**, regardless of faster CAN traffic (417 Hz IMUs, up to 100 Hz motor telemetry, ~30 Hz torque commands).
- **Blank vs. `0` vs. stale:**
  - **Blank (`""`)** means no value was received yet (or not applicable, such as disabled knee motors). Do not replace blanks with `0`.
  - **`0` / `0.0`** means an actual zero value was received or commanded.
  - **Stale** means traffic stopped arriving; check `<joint>_status`, `<joint>_age_s`, `<joint>_motor_age_s`, and `<joint>_current_setpoint_age_s` because the last received value stays displayed while age increases.
- **Active vs. idle rows:** Filter on `running == True` for active closed-loop inference rows (rows at the start with `running == False` were logged while waiting at the prompt before `start`). All 8 files ended via `Ctrl+C` while `running == True`, so shutdown return-to-zero is not captured.
- **Joint naming:**
  - Model/torque columns use short names: `hip_l`, `knee_l`, `hip_r`, `knee_r`.
  - Per-joint sensor/motor columns use full names: `left_hip`, `left_knee`, `right_hip`, `right_knee`.

---

## Column Reference (120 Columns)

### 1. Timing, Run State, and Configuration
| Column(s) | Units / Values | Description |
| --- | --- | --- |
| `monotonic_s` | s | Raspberry Pi monotonic clock timestamp (best for elapsed time / x-axis plots). |
| `wall_iso` | UTC ISO-8601 | Wall-clock timestamp of the CSV row. |
| `running`, `dry_run` | `True` / `False` | Whether the inference loop is running, and whether torque sends are suppressed. |
| `cycles`, `infer_fails`, `overruns` | count | Cumulative loop iterations, failed ML HTTP calls, and missed 10 ms deadlines. |
| `last_cycle_ms`, `last_infer_ms` | ms | Duration of the most recent full control-loop cycle vs. ML server inference alone. |
| `assist_scale`, `clamp_nm` | fraction, Nm | Scale factor applied to raw predictions and Pi-side torque clamp. |
| `ema_alpha`, `output_hz` | float, Hz | Output smoothing factor and configured CAN torque transmit rate. |
| `force_zero`, `mirror_knee` | string, bool | Optional encoder override flags (empty / `False` in these runs). |

### 2. ML Predictions, Torque Targets, and Hip Motion Gate
| Column(s) | Units / Values | Description |
| --- | --- | --- |
| `{hip_l,knee_l,hip_r,knee_r}_raw` | Nm | Raw ML model torque prediction before scaling, clamping, smoothing, sign flip, or gating. |
| `{hip_l,knee_l,hip_r,knee_r}_nm` | Nm | Processed torque target after scaling, clamp, EMA, sign flip, hip gate, and degraded-joint zeroing. |
| `hip_{l,r}_range_deg` | deg | Peak-to-peak hip encoder range over the last 1.87 s window. |
| `hip_{l,r}_gated` | `True` / `False` | `True` when hip torque is forced to `0 Nm` because movement is below threshold or in cooldown. |
| `hip_{l,r}_cooldown_s` | s | Seconds remaining in gate cooldown (blank when not gated). |

### 3. Per-Joint IMU Health & Latest Sample (`<joint>` = `left_hip`, `left_knee`, `right_hip`, `right_knee`)
| Column(s) | Units / Values | Description |
| --- | --- | --- |
| `<joint>_status` | `ok` / `stale` / `absent` | IMU liveness state based on completed accel+gyro pairs. |
| `<joint>_age_s` | s | Time since the last accepted IMU pair for that joint. |
| `<joint>_samples`, `<joint>_span_s`, `<joint>_input_hz` | count, s, Hz | Raw sample count in buffer (max 4096), time span covered, and measured pair rate. |
| `<joint>_ax`, `<joint>_ay`, `<joint>_az` | m/s^2 | Latest linear acceleration reading. |
| `<joint>_gx`, `<joint>_gy`, `<joint>_gz` | rad/s | Latest angular velocity reading. |
| `<joint>_enc_rad` | rad | Latest encoder angle paired into the model input (blank when knee motors are absent). |

### 4. Per-Joint Motor Feedback (`MOTOR_STATUS`, CAN IDs `0x110`-`0x140`)
| Column(s) | Units / Values | Description |
| --- | --- | --- |
| `<joint>_motor_pos_deg` | deg | Motor encoder angle reported by the driver. |
| `<joint>_motor_speed_erpm` | ERPM | Electrical RPM reported by the driver. |
| `<joint>_motor_phase_current_a` | A | Driver-reported motor phase current (not DC battery/input current). |
| `<joint>_motor_temp_c` | C | Motor driver temperature. |
| `<joint>_motor_error` | int | Motor fault code (`0` = no fault). |
| `<joint>_motor_status`, `<joint>_motor_age_s` | string, s | Motor feedback liveness and seconds since last `MOTOR_STATUS` frame. |

### 5. Current Telemetry & Faults
| Column(s) | Units / Values | Description |
| --- | --- | --- |
| `last_fault` | string | Fault reason if the loop stopped due to an error (blank otherwise). |
| `current_calc_kt_nm_per_a` | Nm/A | Nominal torque constant (`1.431` = `0.159 * 9`) used for calculated current. |
| `<joint>_raw_pred_current_calc_a` | A | `raw_pred_nm / 1.431` (what raw ML output would be in amps before Pi/STM32 processing). |
| `<joint>_current_setpoint_a` | A | Post-clamp current requested by the STM32 (`0x310`-`0x340`). Requested current, not measured current. |
| `<joint>_current_setpoint_age_s` | s | Seconds since the last `CURRENT_SETPOINT` frame from that STM32. |
| `degraded_joints` | string | Lists any joints zero-filled / zero-torqued on that row under `--allow-degraded`. |
