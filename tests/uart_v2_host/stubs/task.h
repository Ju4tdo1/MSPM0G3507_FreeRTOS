#ifndef TEST_TASK_H
#define TEST_TASK_H
#include <stdint.h>
extern uint32_t fake_now_ms;
static inline uint32_t xTaskGetTickCount(void) { return fake_now_ms; }
#endif
