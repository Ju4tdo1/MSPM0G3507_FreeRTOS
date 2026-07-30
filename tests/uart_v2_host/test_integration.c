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

#define SENT_CAPACITY 65536U
static Sent sent[SENT_CAPACITY];
static unsigned sent_count;

static UartCamAckFifo ack_queue;

void Uart_CAM_GetSnapshot(CamState *snapshot) { *snapshot = g_cam; }
bool Uart_CAM_PopAck(NudecAck *ack)
{
    if (ack == NULL)
    {
        return false;
    }
    return UartCamAckFifo_Pop(&ack_queue, ack);
}
void Uart_CAM_RecordPingOk(uint32_t now_ms)
{
    g_cam.last_ping_ok_ms = now_ms;
    g_cam.ping_ok_count++;
}
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id,
                          uint16_t sequence)
{
    assert(sent_count < SENT_CAPACITY);
    sent[sent_count++] = (Sent){cmd, task, request_id, sequence};
    return true;
}
uint32_t Uart_CAM_GetTickMs(void) { return fake_now_ms; }

static void reset_fake(void)
{
    memset(&g_cam, 0, sizeof(g_cam));
    memset(sent, 0, sizeof(sent));
    sent_count = 0;
    UartCamAckFifo_Init(&ack_queue);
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

static void push_ack(uint8_t command, uint8_t task, uint16_t request_id,
                     uint8_t result)
{
    NudecAck ack = {
        .sequence = 0U,
        .command = command,
        .task = task,
        .request_id = request_id,
        .result = result,
        .status = 0U
    };

    g_cam.has_ack = true;
    g_cam.ack_count++;
    g_cam.latest_ack = ack;
    g_cam.last_ack_ms = fake_now_ms;
    if (!UartCamAckFifo_Push(&ack_queue, &ack))
    {
        g_cam.ack_queue_overflow_count++;
    }
}

static void ack_last(uint8_t result)
{
    Sent *last = &sent[sent_count - 1U];
    push_ack(last->command, last->task, last->request_id, result);
}

static void test_matching_ack_followed_by_unrelated_ack_completes(void)
{
    VisionCommandStatus status;
    Sent command;

    reset_fake();
    VisionCommand_Init();
    assert(VisionCommand_Request(NUDEC_COMMAND_START, 2U));
    command = sent[0];

    push_ack(command.command, command.task, command.request_id, NUDEC_ACK_OK);
    push_ack(NUDEC_COMMAND_STOP, 6U, 99U, NUDEC_ACK_STATE_CONFLICT);
    VisionCommand_Process(2U);

    VisionCommand_GetStatus(&status);
    assert(status.result == VISION_CMD_ACK_OK);
}

static void test_unrelated_ack_followed_by_matching_ack_completes(void)
{
    VisionCommandStatus status;
    Sent command;

    reset_fake();
    VisionCommand_Init();
    assert(VisionCommand_Request(NUDEC_COMMAND_START, 3U));
    command = sent[0];

    push_ack(NUDEC_COMMAND_STOP, 6U, 99U, NUDEC_ACK_STATE_CONFLICT);
    push_ack(command.command, command.task, command.request_id, NUDEC_ACK_OK);
    VisionCommand_Process(3U);

    VisionCommand_GetStatus(&status);
    assert(status.result == VISION_CMD_ACK_OK);
}

static void test_delayed_ack_completes_on_later_process_cycle(void)
{
    VisionCommandStatus status;
    Sent command;

    reset_fake();
    VisionCommand_Init();
    assert(VisionCommand_Request(NUDEC_COMMAND_START, 4U));
    command = sent[0];

    fake_now_ms = 10U;
    VisionCommand_Process(4U);
    VisionCommand_GetStatus(&status);
    assert(status.result == VISION_CMD_WAITING);

    fake_now_ms = 15U;
    push_ack(command.command, command.task, command.request_id, NUDEC_ACK_OK);
    VisionCommand_Process(4U);
    VisionCommand_GetStatus(&status);
    assert(status.result == VISION_CMD_ACK_OK);
}

static void test_ack_queue_full_drops_newest_and_preserves_order(void)
{
    NudecAck ack;
    uint16_t request_id;

    reset_fake();
    for (request_id = 1U; request_id <= 9U; ++request_id)
    {
        push_ack(NUDEC_COMMAND_START, 2U, request_id, NUDEC_ACK_OK);
    }

    assert(g_cam.ack_count == 9U);
    assert(g_cam.ack_queue_overflow_count == 1U);
    assert(g_cam.latest_ack.request_id == 9U);
    for (request_id = 1U; request_id <= 8U; ++request_id)
    {
        assert(Uart_CAM_PopAck(&ack));
        assert(ack.request_id == request_id);
    }
    assert(!Uart_CAM_PopAck(&ack));
}

static void test_command_sequence_wrap_includes_zero(void)
{
    unsigned i;

    reset_fake();
    VisionCommand_Init();
    for (i = 0U; i < 65536U; ++i)
    {
        assert(VisionCommand_Request(NUDEC_COMMAND_START, 2U));
        ack_last(NUDEC_ACK_OK);
        VisionCommand_Process(2U);
    }

    assert(sent[65534U].sequence == 65535U);
    assert(sent[65535U].sequence == 0U);
}

static void test_request_id_wrap_skips_zero(void)
{
    unsigned i;

    reset_fake();
    VisionCommand_Init();
    for (i = 0U; i < 65536U; ++i)
    {
        assert(VisionCommand_Request(NUDEC_COMMAND_START, 2U));
        assert(sent[i].request_id != 0U);
        ack_last(NUDEC_ACK_OK);
        VisionCommand_Process(2U);
    }

    assert(sent[65534U].request_id == 65535U);
    assert(sent[65535U].request_id == 1U);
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
    assert(sent[1].sequence == (uint16_t)(sent[0].sequence + 1U));
    assert(sent[2].sequence == (uint16_t)(sent[1].sequence + 1U));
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
    test_matching_ack_followed_by_unrelated_ack_completes();
    test_unrelated_ack_followed_by_matching_ack_completes();
    test_delayed_ack_completes_on_later_process_cycle();
    test_ack_queue_full_drops_newest_and_preserves_order();
    test_command_sequence_wrap_includes_zero();
    test_request_id_wrap_skips_zero();
    test_retry_identity();
    test_three_unique_sequences();
    test_ready_start_and_t3_timeout();
    puts("uart_v2_host: PASS");
    return 0;
}
