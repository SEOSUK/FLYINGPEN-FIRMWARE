---
title: World-Y position disturbance observer
page_id: y-position-dob
---

The position PID's world-Y velocity reference is compensated by a DOB around
the inner velocity loop. X/Z position/velocity gains and all attitude/rate
integrators are unchanged. The CF21BL velocity-Y integral default is zero;
the experiment YAML also sets `posCtlPid.yKi=0` and `velCtlPid.vyKi=0`.

## Model and sign

With `u` the final Y velocity reference [m/s] and `v` the onboard estimated
world-Y velocity [m/s], the nominal inner-loop model is

```
tau * dv/dt + v = u + d
P_position(s) = 1 / (s * (tau*s + 1))
Q(s) = (omega / (s + omega))^2
d_hat = Q(s) * ((tau*s + 1)*v - u)
u = clamp(u_position_PID - d_hat, +/- position_velocity_limit)
```

This estimates a velocity-input-equivalent disturbance, not a wind force or
acceleration. Positive Y disturbance produces a negative Y correction.
Velocity is supplied by the existing state estimator; no numerical mocap
position differentiation is used. Two matched backward-Euler low-pass filters
implement Q. The derivative term is realized as `omega*(v_filter1-v_filter2)`.
The observer uses the previous, compensated, speed-limited command as its input.
The nominal model deliberately includes the inner velocity controller; its
time constant must be checked on the actual aircraft.

## Parameters

| Parameter | Firmware default | Experiment YAML | Meaning |
|---|---:|---:|---|
| `posCtlPid.yDobEn` | 0 | 1 | Enable world-Y position compensation |
| `posCtlPid.yDobHz` | 0.5 | 0.5 | Frequency of each Q-filter pole [Hz], not the combined -3 dB bandwidth |
| `posCtlPid.yDobTau` | 0.4 | 0.4 | Nominal closed velocity-loop time constant [s] |
| `posCtlPid.yDobMax` | 0.15 | 0.15 | Absolute estimate/correction bound [m/s] |

These are initial test settings, not identified or flight-validated gains.
With `vyKp=20`, a 0.15 m/s compensation alone corresponds to 3 degrees of
proportional world-Y attitude demand before yaw rotation.

Compensation runs only in world-frame PID (`velCtlPid.frameMode=1`) with
absolute Y position control and automatic horizontal/vertical control. It
bypasses direct velocity, yaw-aligned, and manual roll/pitch-rate modes.
The custom contact controller writes absolute references, so the DOB remains
available during contact motion. It tracks the commanded Y reference; it does
not prevent that reference from drifting due to upstream contact estimation.

## Limits and lifecycle

The bounded estimate is subtracted from the Y position PID output, and the
result retains the existing Y velocity limit. The filter state is projected
when the estimate hits its bound to avoid hidden windup. Inner velocity-PID
output limits and subsequent body roll/pitch clipping freeze learning on the
next position sample. This detects software command limits, not individual
motor saturation or every possible loss of control authority.

Disabling the observer, leaving eligible control modes, resetting the position
controller (including its existing zero-thrust reset), and changing DOB tuning
clear/reinitialize the observer. Startup at nonzero velocity starts with zero
compensation. Invalid settings or nonfinite measurements bypass compensation.
Cutoffs above one tenth of the sampling rate are rejected.

## Telemetry and deployment

The `posYDob` log group exposes `hat`, `corr`, `base`, `cmd` [m/s] and `active`.
The ROS `flying_pen_y_dob` block records these plus `posCtl.targetVY` at 20 Hz.
The normal-estimator CSV appends `yDobHat`, `yDobCorrection`, `yDobBaseV`,
`yDobCommandV`, `yDobActive`, and `yPidTargetV`; existing column positions are
preserved. Missing telemetry is written as NaN.

Flash the new CF21BL firmware before starting the updated ROS configuration,
which references the new parameter/log names. Restart the Crazyflie server
and data logger. No automatic flashing or live parameter writes are performed.

Host tests are saved in `hitl_ws/firmware_changes/y_position_dob/tests`:
`test_y_dob.c` tests the actual observer on a simple inner-loop model, while
`test_controller_integration.py` compiles the controller with mocked PID/I/O
dependencies to check world-axis isolation, mode gating, reset, and saturation.
These tests and a firmware build do not replace an aircraft experiment.

The design uses the standard filtered nominal-inverse DOB structure described
in [Shim et al., DOB tutorial](https://arxiv.org/abs/1601.02075).
