/**
 * @file competition_control.h
 * @brief Competition start gate, local timer and MaixCAM command lifecycle.
 *
 * Vehicle motion remains authoritative on MSPM0.  Camera, UART or recorder
 * faults after start are latched for display but never stop the vehicle.
 */
#ifndef __COMPETITION_CONTROL_H
#define __COMPETITION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    COMPETITION_IDLE = 0,
    COMPETITION_RUNNING,
    COMPETITION_FINISHED,
    COMPETITION_T3_TIMEOUT,
    COMPETITION_ABORTED
} CompetitionRunState;

#define COMPETITION_FAULT_UART_LOST   0x01U
#define COMPETITION_FAULT_BALL_LOST   0x02U
#define COMPETITION_FAULT_PI_LOST     0x04U
#define COMPETITION_FAULT_CMD         0x08U

typedef struct {
    CompetitionRunState state;
    uint8_t task;
    uint8_t fault_flags;
    uint32_t start_ms;
    uint32_t stop_ms;
} CompetitionStatus;

void Competition_Init(void);

/**
 * Poll communication, READY and task completion. local_ready contains TI-side
 * prerequisites (stepper zero, line sensor, battery, etc.).
 */
void Competition_Process(bool local_ready);

/** Physical start key. Returns true only when READY and the run was started. */
bool Competition_TryStart(bool local_ready);

/** Route code calls this for T2/T4/T5/T6 when local motion is complete. */
void Competition_NotifyRouteDone(void);

/** Local emergency/safety stop. This is the only post-start remote-independent stop. */
void Competition_EmergencyStop(void);

bool Competition_IsReady(void);
void Competition_GetStatus(CompetitionStatus *status);
uint32_t Competition_ElapsedMs(void);

#endif
