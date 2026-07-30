#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Uart_CAM_fake.h"
#include "competition_control.h"
#include "ready_gate.h"
#include "vision_command.h"

uint32_t fake_now_ms;
CamState g_cam;

typedef struct {
    uint8_t command;
    uint8_t task;
    uint16_t request_id;
    uint16_t sequence;
} Sent;

static Sent sent[64];
static unsigned sent_count;

void Uart_CAM_GetSnapshot(CamState *snapshot) { *snapshot = g_cam; }
void Uart_CAM_RecordPingOk(uint32_t now_ms)
{
    g_cam.last_ping_ok_ms = now_ms;
    g_cam.ping_ok_count++;
}
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id,
                          uint16_t sequence)
{
    sent[sent_count++] = (Sent){cmd, task, request_id, sequence};
    return true;
}
uint32_t Uart_CAM_GetTickMs(void) { return fake_now_ms; }

static void reset_fake(void)
{
    memset(&g_cam, 0, sizeof(g_cam));
    memset(sent, 0, sizeof(sent));
    sent_count = 0;
    fake_now_ms = 0;
}

static void set_observation(uint16_t sequence, uint8_t task, uint8_t status,
                            int16_t x)
{
    g_cam.has_observation = true;
    g_cam.observation_count++;
    g_cam.last_obs_ms = fake_now_ms;
    g_cam.latest_obs.sequence = sequence;
    g_cam.latest_obs.task = task;
    g_cam.latest_obs.status = status;
    g_cam.latest_obs.ball_x_tenth_mm = x;
}

static void ack_last(uint8_t result)
{
    Sent *last = &sent[sent_count - 1U];
    g_cam.has_ack = true;
    g_cam.ack_count++;
    g_cam.latest_ack.command = last->command;
    g_cam.latest_ack.task = last->task;
    g_cam.latest_ack.request_id = last->request_id;
    g_cam.latest_ack.result = result;
}

static void test_retry_identity(void)
{
    reset_fake();
    VisionCommand_Init();
    fake_now_ms = 1000;
    VisionCommand_Process(4);
    assert(sent_count == 1U && sent[0].command == NUDEC_COMMAND_PING);
    fake_now_ms = 1020;
    VisionCommand_Process(4);
    fake_now_ms = 1040;
    VisionCommand_Process(4);
    fake_now_ms = 1060;
    VisionCommand_Process(4);
    assert(sent_count == 3U);
    assert(sent[0].request_id == sent[1].request_id);
    assert(sent[1].request_id == sent[2].request_id);
}

static void test_three_unique_sequences(void)
{
    const uint8_t status = NUDEC_FLAG_VISION_READY
        | NUDEC_FLAG_PI_LINK_ALIVE | NUDEC_FLAG_PI_ARMED;
    reset_fake();
    g_cam.ping_ok_count = 1U;
    g_cam.last_ping_ok_ms = 1000U;
    fake_now_ms = 1000U;
    set_observation(7, 2, status, 0);
    ready_gate_reset();
    assert(!ready_gate_check(2, true));
    assert(!ready_gate_check(2, true));
    assert(!ready_gate_check(2, true));
    set_observation(8, 2, status, 0);
    assert(!ready_gate_check(2, true));
    set_observation(9, 2, status, 0);
    assert(ready_gate_check(2, true));
}

static void test_ready_start_and_t3_timeout(void)
{
    const uint8_t ready_status = NUDEC_FLAG_BALL_VALID
        | NUDEC_FLAG_VISION_READY | NUDEC_FLAG_PI_LINK_ALIVE
        | NUDEC_FLAG_PI_ARMED;
    unsigned before_start;
    CompetitionStatus status;

    reset_fake();
    Competition_Init();
    fake_now_ms = 1000;
    set_observation(1, 3, ready_status, 0);
    Competition_Process(true);
    assert(sent_count == 1U && sent[0].command == NUDEC_COMMAND_PING);
    ack_last(NUDEC_ACK_OK);
    fake_now_ms = 1010;
    Competition_Process(true);
    assert(g_cam.ping_ok_count == 1U);

    fake_now_ms = 1020;
    set_observation(2, 3, ready_status, 0);
    Competition_Process(true);
    fake_now_ms = 1030;
    set_observation(3, 3, ready_status, 0);
    Competition_Process(true);
    fake_now_ms = 1040;
    set_observation(4, 3, ready_status, 0);
    Competition_Process(true);
    assert(Competition_IsReady());

    before_start = sent_count;
    assert(Competition_TryStart(true));
    assert(sent_count == before_start + 1U);
    assert(sent[sent_count - 1U].command == NUDEC_COMMAND_START);

    /* Lost START ACK and stale vision do not stop before local timeout. */
    fake_now_ms = 1240;
    Competition_Process(true);
    Competition_GetStatus(&status);
    assert(status.state == COMPETITION_RUNNING);
    fake_now_ms = 6040;
    Competition_Process(true);
    Competition_GetStatus(&status);
    assert(status.state == COMPETITION_T3_TIMEOUT);
    assert((status.fault_flags & COMPETITION_FAULT_UART_LOST) != 0U);
    assert(sent[sent_count - 1U].command == NUDEC_COMMAND_STOP);
}

int main(void)
{
    test_retry_identity();
    test_three_unique_sequences();
    test_ready_start_and_t3_timeout();
    puts("uart_v2_host: PASS");
    return 0;
}
