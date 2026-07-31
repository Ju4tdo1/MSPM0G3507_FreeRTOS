# ZDT Ball Feedforward Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a configurable 50 ms ball-velocity feedforward term and safe 0..40 degree angle mapping to the existing camera-to-ZDT control loop.

**Architecture:** Keep the pure stateful calculation in `zdt_ball_control.c/.h`. `move.c` will read the latest camera observation, call the calculator, and continue to publish the resulting angle through the existing FreeRTOS queue. The calculator will own duplicate-sequence suppression, velocity limiting, direction mapping, neutral fallback, and mechanical clamping; it will not include FreeRTOS or motor-driver headers.

**Tech Stack:** C99-compatible embedded C, Keil ARM Compiler 6, existing host-side C tests compiled with the local C compiler, FreeRTOS queue integration.

---

## File Map

- Create `USER/Module/Board_Driver/zdt_ball_control.h`: configuration macros, state type, and pure calculator API.
- Create `USER/Module/Board_Driver/zdt_ball_control.c`: 50 ms velocity estimator, correction-to-angle mapping, duplicate handling, and safety clamps.
- Modify `USER/Module/Board_Device/move.c:1-135`: include the calculator, initialize its state, update it from the camera observation, and send its angle.
- Modify `USER/Module/Board_Device/move.h`: expose no new application API; retain the existing `Balance_Angle()` interface.
- Modify `empty_LP_MSPM0G3507_nortos_keil.uvprojx`: add the new C and H files to the existing `USER/Module` group so Keil builds the implementation.
- Create `tests/zdt_ball_control_test.c`: host tests for the pure calculator.

### Task 1: Write the failing calculator tests

**Files:** Create `tests/zdt_ball_control_test.c`; create `USER/Module/Board_Driver/zdt_ball_control.h` with declarations only if needed for test compilation.

- [ ] **Step 1: Add tests for initialization and neutral output.** Use an initialized state and call `ZdtBallControl_Update(&state, 1u, 0, 0.0f, 0.0f)`. Assert the result is 15 degrees.
- [ ] **Step 2: Add tests for the configured sign and velocity feedforward.** With a positive position correction and positive ball velocity, assert the default direction produces an angle below 15 degrees. Change the test's compile-time direction override to `1` only in a separate compile command and assert the result is above 15 degrees.
- [ ] **Step 3: Add tests for 50 ms velocity calculation.** Submit sequence 1 at position 0, then sequence 2 at position 100. Assert the state velocity is 2000 tenth-mm/s and the resulting angle includes `Kv * 2000`.
- [ ] **Step 4: Add tests for duplicate sequence handling.** Submit sequence 2 again with a different position and assert the state velocity and angle remain unchanged; this proves the PID caller can avoid integrating duplicate frames.
- [ ] **Step 5: Add tests for velocity cap, deadband, and angle limits.** Assert a small velocity becomes zero, a large velocity is capped, and both positive and negative corrections return only values in 0..40 degrees.
- [ ] **Step 6: Run the test before implementation.** Run `cc -std=c99 -Wall -Wextra -Werror -IUSER/Module/Board_Driver tests/zdt_ball_control_test.c USER/Module/Board_Driver/zdt_ball_control.c -o tests/zdt_ball_control_test.exe; tests/zdt_ball_control_test.exe`. Expected result: compilation fails because the API and implementation do not exist.

### Task 2: Implement the pure calculator

**Files:** Create `USER/Module/Board_Driver/zdt_ball_control.h` and `USER/Module/Board_Driver/zdt_ball_control.c`.

- [ ] **Step 1: Define the configuration interface.** Add these defaults in the header so hardware tuning changes one file:

```c
#define ZDT_BALL_NEUTRAL_ANGLE_DEG       (15.0f)
#define ZDT_BALL_MIN_ANGLE_DEG           (0.0f)
#define ZDT_BALL_MAX_ANGLE_DEG           (40.0f)
#define ZDT_BALL_POSITION_DIRECTION      (-1.0f)
#define ZDT_BALL_SAMPLE_PERIOD_S         (0.05f)
#define ZDT_BALL_VELOCITY_DEADBAND       (20.0f)
#define ZDT_BALL_VELOCITY_MAX            (4000.0f)
#define ZDT_BALL_VELOCITY_FEEDFORWARD_K  (0.0f)
```

- [ ] **Step 2: Define the state and API.** The state must contain `initialized`, `last_sequence`, `last_position_tenth_mm`, `velocity_tenth_mm_s`, and `last_angle_deg`. Define `ZdtBallControl_Init()`, `ZdtBallControl_IsNewSequence(state, sequence)`, and `ZdtBallControl_Update(state, sequence, position_tenth_mm, correction_deg, velocity_feedforward_k)`; return the safe angle as `float`.
- [ ] **Step 3: Implement first-observation behavior.** On the first observation, initialize the position and sequence history, set velocity to zero, and return neutral plus the supplied correction mapped by `ZDT_BALL_POSITION_DIRECTION`.
- [ ] **Step 4: Implement new-sequence velocity.** For a changed sequence, calculate `(position - last_position) / 0.05`, apply the deadband and symmetric cap, store the result, then update the history. For an unchanged sequence, do not modify velocity or the last angle.
- [ ] **Step 5: Implement correction mapping and safety fallback.** For a new sequence calculate `neutral + direction * (correction + gain * velocity)`. If the result is not finite, use neutral. Clamp to 0..40 degrees. On duplicates return the cached last angle.
- [ ] **Step 6: Run the focused tests.** Re-run the Task 1 command and require all assertions to pass with no compiler warnings.

### Task 3: Integrate the calculator into `Balance_Angle()`

**Files:** Modify `USER/Module/Board_Device/move.c:1-135`.

- [ ] **Step 1: Add the module include and static state.** Include `zdt_ball_control.h` and add `static ZdtBallControl zdt_ball_control;` beside the existing `cam_ball_safety` state.
- [ ] **Step 2: Initialize the state before the ZDT task loop.** In `vZDTTask()` in `empty.c`, call `ZdtBallControl_Init(&zdt_ball_control)` through a new `ZdtBallControl_Reset()` wrapper in `move.c`, or initialize lazily on the first observation. Use lazy initialization to avoid changing the task boundary and keep the state private to `move.c`.
- [ ] **Step 3: Replace the angle conversion block.** Keep `Balance_pid_obj.target = 0` and the existing control-error unit conversion. Call `ZdtBallControl_IsNewSequence()` before `positional_PID()`; call `positional_PID()` only when it returns true, so duplicate frames do not accumulate integral. On duplicate frames pass the prior correction and reuse the calculator's cached angle. Pass the PID correction and configured velocity feedforward gain into `ZdtBallControl_Update()`.
- [ ] **Step 4: Publish a valid queue command every ZDT cycle.** Set `ZDT_Control.Speed = 0`, `ZDT_Control.stop = 0`, and `ZDT_Control.angle` to the calculator result before `xQueueSend()`. This preserves the current blocking queue handshake while avoiding stale Speed/stop fields.
- [ ] **Step 5: Add comments explaining units and sign.** Document that `ball_x_tenth_mm` is used only for velocity, `control_error_tenth_mm / 100` remains the PID correction input, the sample period is 50 ms, and positive camera motion maps to a lower angle by default.
- [ ] **Step 6: Update the Keil project file.** Add both new files adjacent to the existing `cam_ball_safety.c/.h` entries under `USER/Module`.

### Task 4: Verify embedded integration and regressions

**Files:** No new source files.

- [ ] **Step 1: Run all existing host tests.** Build and run each `tests/*_test.c` using its existing command pattern, including the new focused test. Expected result: every executable exits with status 0.
- [ ] **Step 2: Build the Keil target.** Run the existing Keil build command or open target `empty_LP_MSPM0G3507_nortos_keil`; require 0 errors and 0 warnings. Confirm the build log contains both `compiling zdt_ball_control.c...` and `compiling move.c...`.
- [ ] **Step 3: Inspect the final diff.** Run `git diff --check` and confirm only the calculator, integration, project registration, and tests changed; do not stage existing generated `Objects` files unless the user explicitly requests build artifacts.
- [ ] **Step 4: Record hardware tuning procedure in comments.** Start with `ZDT_BALL_VELOCITY_FEEDFORWARD_K` at 0, confirm neutral is 15 degrees, move the ball in the positive camera direction, and change only `ZDT_BALL_POSITION_DIRECTION` if the measured motor motion is opposite.
