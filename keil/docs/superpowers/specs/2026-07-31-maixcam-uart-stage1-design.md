# MaixCAM UART v2 Stage 1 Design

## Scope

This stage makes UART2 reception from MaixCAM observable and reliable without
starting the vehicle, sending protocol commands, or changing the existing
vehicle and stepper control paths.

## Hardware Interface

- MaixCAM UART1 TX (A19) connects to MSPM0 UART2 RX (PA22).
- MaixCAM UART1 RX (A18) connects to MSPM0 UART2 TX (PA21).
- Both devices share ground and use 3.3 V TTL logic.

## Architecture

The UART2 ISR is limited to draining RX bytes into the existing 256-byte ring
buffer and recording hardware/ring overflow events. It does not parse frames,
send data, operate motors, or update the LCD.

A low-priority FreeRTOS link task runs at a period no greater than 10 ms. It
drains the ring buffer through the fixed UART v2 reference parser. Every valid
observation is timestamped with the FreeRTOS tick time and published as one
consistent snapshot. Parser counters are copied as deltas so discard counts
are never counted more than once.

## Stage 1 Observable State

The stage exposes a snapshot containing the latest observation and these
diagnostics: valid observation count, ACK count, invalid/CRC frame count,
discarded byte count, RX overflow count, latest observation age, and current
UART freshness. A diagnostic display may consume the snapshot at a bounded,
low refresh rate.

## Acceptance Test

With vehicle and stepper outputs disabled, flash the firmware and connect a
MaixCAM or the Windows simulator at 115200/8N1. Confirm that valid observations
advance the count and update the task/status fields; malformed data changes
the invalid/discard counters without corrupting later frames; disconnecting the
link makes the observation stale after 200 ms; reconnecting restores fresh
observations. RX overflow remains zero during the test.

## Explicitly Deferred

PING, command request IDs, ACK matching, READY gating, KEY4 start behavior,
official timing, route completion, STOP, and visual PID safety behavior are
separate stages and are not changed in Stage 1.
