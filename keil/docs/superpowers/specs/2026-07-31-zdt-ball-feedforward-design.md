# ZDT Ball Position Feedforward Design

## Scope

Add a tunable ball-velocity feedforward term to the existing camera-to-ZDT
position control path. This is limited to `Balance_Angle()` and the ZDT angle
command it publishes. It does not change the camera UART protocol, vehicle
control, or the separate screw stepper controller.

## Known Mechanical Conventions

- The ZDT motor's neutral, level-rod position is 15 degrees.
- The mechanically permitted ZDT target range is 0 through 40 degrees.
- A ball moving in the positive camera-coordinate direction requires a lower
  ZDT target angle. The default position-to-angle direction is therefore -1.
- The camera sends one observation every 50 ms.

The direction remains a named configuration macro so it can be changed to +1
after a hardware sign test without modifying the control algorithm.

## Controller

For each new camera observation, calculate the ball velocity from the change
in `ball_x_tenth_mm` divided by 0.05 seconds. The controller output is:

`angle = neutral + direction * (P(error) + I(error) + D(error) + Kv(velocity))`

The result is clamped to the mechanical range before it is sent to the ZDT
position command. The existing PID object continues to provide P, I, and D;
the new velocity contribution is separate from the PID derivative so its gain
and sign are independently tunable.

The velocity estimate is updated only when the camera observation sequence
changes. Duplicate observations keep the last ZDT command and do not add to
the PID integral. A configurable velocity deadband and maximum magnitude
reduce camera quantization noise and bound the feedforward command.

## Configuration Interface

The public ZDT control header will define comments and macros for:

- neutral angle, minimum angle, maximum angle, and coordinate direction;
- camera sample period, velocity deadband, and velocity cap;
- velocity feedforward gain; and
- initial PID gains and output limits.

Initial gains remain zero except for intentionally configured values. This
prevents enabling a potentially unsafe controller based on unmeasured plant
constants. Hardware tuning changes only these macros.

## Safety and Error Handling

The command is always clamped to 0 through 40 degrees. A non-finite computed
command falls back to the 15-degree neutral target. The implementation does
not issue a second command for a duplicate camera sequence. Existing camera
freshness/ball-valid protection is left unchanged because it is currently
disabled in `Balance_Angle()` and must be enabled as a separate safety change.

## Verification

Add host-side tests for velocity estimation, direction mapping, neutral output,
angle clamping, duplicate-sequence handling, and the adjustable sign macro.
Compile the tests with the existing Windows host-test pattern. Hardware testing
starts with zero feedforward and low proportional gain, then identifies the
correct sign and increases the velocity gain until braking improves without
oscillation.
