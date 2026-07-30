# MaixCAM UART v2 Stage 1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reliably receive and inspect MaixCAM UART v2 frames at a 10 ms cadence without modifying vehicle or stepper outputs.

**Architecture:** UART2 ISR appends bytes to the existing ring buffer and records only overflow events. A new `CamLink` FreeRTOS task drains the buffer at 10 ms, parses the fixed reference protocol, and writes one versioned state snapshot. Pure state publication and freshness logic is kept in a hardware-independent module so it can be tested on the host.

**Tech Stack:** C11-compatible C, FreeRTOS, TI MSPM0 DriverLib, Keil MDK, existing `nudec_uart_protocol` reference parser.

---

## File Structure

- Create: `keil/USER/Module/Board_Driver/cam_link_state.h` - snapshot and counter API with no DriverLib dependency.
- Create: `keil/USER/Module/Board_Driver/cam_link_state.c` - versioned state publication, counter deltas, and freshness calculation.
- Create: `keil/tests/cam_link_state_test.c` - host assertions for publication, parser counter deltas, and 200 ms freshness boundary.
- Modify: `keil/USER/Module/Board_Driver/Uart_CAM.h` - expose immutable snapshot retrieval and remove mutable global-state access from consumers.
- Modify: `keil/USER/Module/Board_Driver/Uart_CAM.c` - enable UART2 NVIC delivery, record ring/hardware overflow events, parse in task context, and publish snapshots.
- Modify: `empty.c` - create a `CamLink` task that calls `Uart_CAM_Process()` every 10 ms; remove the existing 50 ms call from the LED task.
- Modify: `keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx` - add `cam_link_state.c` and `.h` to the existing `USER/Module` group.

### Task 1: Test the Link-State Contract

**Files:**
- Create: `keil/tests/cam_link_state_test.c`
- Create: `keil/USER/Module/Board_Driver/cam_link_state.h`
- Create: `keil/USER/Module/Board_Driver/cam_link_state.c`

- [ ] **Step 1: Write the failing host test**

```c
#include <assert.h>
#include "cam_link_state.h"

int main(void)
{
    CamLinkState state;
    NudecObservation observation = { 7u, -12, 34, NUDEC_FLAG_BALL_VALID, 3u };

    CamLinkState_Init(&state);
    CamLinkState_PublishObservation(&state, &observation, 1000u);
    assert(CamLinkState_IsObservationFresh(&state, 1200u));
    assert(!CamLinkState_IsObservationFresh(&state, 1201u));
    assert(state.snapshot.observation_count == 1u);
    assert(state.snapshot.latest_observation.sequence == 7u);

    CamLinkState_AccumulateParserCounters(&state, 2u, 3u);
    CamLinkState_AccumulateParserCounters(&state, 2u, 3u);
    assert(state.snapshot.invalid_frame_count == 2u);
    assert(state.snapshot.discarded_byte_count == 3u);
    return 0;
}
```

- [ ] **Step 2: Compile and run the test to verify it fails**

Run from `keil` after checking the available host compiler:

```powershell
gcc -std=c11 -Wall -Wextra -I USER/Module/Board_Driver tests/cam_link_state_test.c USER/Module/Board_Driver/cam_link_state.c USER/Module/Board_Driver/nudec_uart_protocol.c -o tests/cam_link_state_test.exe
& .\tests\cam_link_state_test.exe
```

Expected: compilation fails because `cam_link_state.h` and its functions do not yet exist.

- [ ] **Step 3: Implement the minimal hardware-independent state module**

`cam_link_state.h` defines `CamLinkSnapshot` with `latest_observation`, `latest_ack`, `observation_count`, `ack_count`, `invalid_frame_count`, `discarded_byte_count`, `rx_overflow_count`, `last_observation_ms`, `has_observation`, and `has_ack`; it defines `CamLinkState` with that snapshot plus the last parser counter values and a volatile version counter. Its public functions are:

```c
void CamLinkState_Init(CamLinkState *state);
void CamLinkState_PublishObservation(CamLinkState *state, const NudecObservation *observation, uint32_t now_ms);
void CamLinkState_PublishAck(CamLinkState *state, const NudecAck *ack);
void CamLinkState_RecordRxOverflow(CamLinkState *state);
void CamLinkState_AccumulateParserCounters(CamLinkState *state, uint32_t invalid_frames, uint32_t discarded_bytes);
bool CamLinkState_IsObservationFresh(const CamLinkState *state, uint32_t now_ms);
bool CamLinkState_ReadSnapshot(const CamLinkState *state, CamLinkSnapshot *snapshot);
```

Each writer increments `version` before and after changing the snapshot. `CamLinkState_ReadSnapshot()` retries until it copies an unchanged even version. Counter accumulation adds only `parser_total - previous_parser_total`, relying on unsigned natural wraparound. Freshness is true only when `now_ms - last_observation_ms <= 200u`.

- [ ] **Step 4: Rebuild and run the host test**

Run:

```powershell
gcc -std=c11 -Wall -Wextra -I USER/Module/Board_Driver tests/cam_link_state_test.c USER/Module/Board_Driver/cam_link_state.c USER/Module/Board_Driver/nudec_uart_protocol.c -o tests/cam_link_state_test.exe
& .\tests\cam_link_state_test.exe
```

Expected: exit code 0 with no assertion failure.

- [ ] **Step 5: Commit the tested state module**

```powershell
git add USER/Module/Board_Driver/cam_link_state.h USER/Module/Board_Driver/cam_link_state.c tests/cam_link_state_test.c
git commit -m "feat: add testable CAM link state"
```

### Task 2: Connect UART2 ISR and Parser to the State Module

**Files:**
- Modify: `keil/USER/Module/Board_Driver/Uart_CAM.h`
- Modify: `keil/USER/Module/Board_Driver/Uart_CAM.c`
- Modify: `keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx`

- [ ] **Step 1: Extend the failing host test with ACK and overflow behavior**

```c
NudecAck ack = { 9u, NUDEC_COMMAND_PING, 3u, 4u, NUDEC_ACK_OK, NUDEC_FLAG_PI_ARMED };
CamLinkState_PublishAck(&state, &ack);
CamLinkState_RecordRxOverflow(&state);
assert(state.snapshot.ack_count == 1u);
assert(state.snapshot.rx_overflow_count == 1u);
assert(state.snapshot.latest_ack.request_id == 4u);
```

- [ ] **Step 2: Run the test and verify the new assertions fail**

Run the Task 1 host command. Expected: failure because the new state behavior has not been implemented.

- [ ] **Step 3: Make UART behavior conform to the state API**

In `Uart_CAM.c`:

```c
NVIC_SetPriority(UART_CAM_INST_INT_IRQN, 4U);
NVIC_ClearPendingIRQ(UART_CAM_INST_INT_IRQN);
NVIC_EnableIRQ(UART_CAM_INST_INT_IRQN);
```

Place those calls after enabling UART RX/overrun interrupt sources and before normal operation. Replace direct writes to `g_cam` with state-publication functions in `Uart_CAM_Process()`. On ISR ring full or hardware overrun, increment a pending overflow event count; consume those events in `Uart_CAM_Process()` with `CamLinkState_RecordRxOverflow()`. After draining bytes, call `CamLinkState_AccumulateParserCounters()` once with parser totals. Do not change frame length, CRC, byte order, flags, commands, ACK results, or command sending in this stage.

In `Uart_CAM.h`, replace `extern CamState g_cam;` with:

```c
bool Uart_CAM_ReadSnapshot(CamLinkSnapshot *snapshot);
bool Uart_CAM_IsObservationFresh(void);
```

`Uart_CAM_ReadSnapshot()` delegates to `CamLinkState_ReadSnapshot()`, and `Uart_CAM_IsObservationFresh()` uses `xTaskGetTickCount()` and `CamLinkState_IsObservationFresh()`.

Add the two new state files to the existing Keil `USER/Module` project group. Retain `Uart_CAM.c` as the sole compilation unit that includes `nudec_uart_protocol.c`.

- [ ] **Step 4: Run the full host test after implementation**

Run the Task 1 host command. Expected: exit code 0; the ACK/overflow assertions and prior freshness/counter assertions all pass.

- [ ] **Step 5: Build the Keil target**

Run:

```powershell
& 'D:\Keil5 MDK\UV4\UV4.exe' -b '.\empty_LP_MSPM0G3507_nortos_keil.uvprojx' -j0 -o '.\cam_stage1_build.log'
```

Expected: exit code 0 and the log reports `0 Error(s)`; warnings are recorded verbatim for review.

### Task 3: Schedule the Link Processor and Perform the First Flash Test

**Files:**
- Modify: `empty.c`

- [ ] **Step 1: Add a dedicated CamLink FreeRTOS task**

Add a static task declaration with a 256-word stack and priority 1:

```c
static StaticTask_t cam_link_task_tcb;
static StackType_t cam_link_task_stack[256];
static void vCamLinkTask(void *pvParameters);
```

Create it after `Uart_CAM_Init()` and before `vTaskStartScheduler()`:

```c
xTaskCreateStatic(vCamLinkTask, "CamLink", 256u, NULL, 1u,
                  cam_link_task_stack, &cam_link_task_tcb);
```

Implement it as:

```c
static void vCamLinkTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        Uart_CAM_Process();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

Remove the `Uart_CAM_Process()` call from `vLedBlinkTask()` so parsing is not delayed by the LED task's 50 ms period. Do not change `vTASKTask`, `vPrintTask`, `vZDTTask`, motor targets, PID modes, key handling, or LCD output in this task.

- [ ] **Step 2: Rebuild the Keil target**

Run the Task 2 Keil build command. Expected: exit code 0 and `0 Error(s)`.

- [ ] **Step 3: Flash and test on the target board**

Flash the generated image. Connect MaixCAM UART1 at 115200/8N1 using `A19 -> PA22`, `A18 <- PA21`, common ground, and 3.3 V TTL. With all vehicle and stepper functions left idle, verify:

```text
valid observation frames increase observation_count
malformed bytes increase invalid/discard counters without blocking later valid frames
unplugging CAM makes freshness false after 200 ms
reconnecting CAM makes freshness true after the next valid frame
rx_overflow_count stays zero during a normal continuous stream
```

- [ ] **Step 4: Record the board result before proceeding**

Record the firmware commit, board/simulator used, observed counters, disconnect/reconnect result, and any Keil warnings in the Stage 1 test note. Stop after this point and wait for user confirmation before implementing PING, ACK transaction handling, READY gating, or any output control.

- [ ] **Step 5: Commit the board-ready Stage 1 integration**

```powershell
git add ../empty.c USER/Module/Board_Driver/Uart_CAM.c USER/Module/Board_Driver/Uart_CAM.h empty_LP_MSPM0G3507_nortos_keil.uvprojx
git commit -m "feat: schedule reliable MaixCAM UART reception"
```

## Plan Self-Review

- Spec coverage: ISR restrictions, 10 ms draining, tick timestamps, non-duplicated parser statistics, shared-state snapshots, 200 ms freshness, and a no-output flash test are mapped to Tasks 1-3.
- Intentional scope exclusion: PING, START/STOP, ACK policy, READY, key actions, LCD presentation, routes, and visual PID remain excluded as specified.
- Type consistency: all public state types are defined in `cam_link_state.h`; UART code consumes the same `CamLinkSnapshot` type.
- Placeholder scan: no deferred implementation markers are used; the only stop point is the user-requested hardware-test gate.
