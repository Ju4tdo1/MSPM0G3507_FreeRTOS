#!/bin/sh
set -eu

test_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_dir=$(CDPATH= cd -- "$test_dir/../.." && pwd)
module_dir="$repo_dir/keil/USER/Module/Board_Driver"
test_output="${TMPDIR:-/tmp}/nuedc_uart_v2_host_test"
balance_output="${TMPDIR:-/tmp}/nuedc_balance_recovery_host_test"
cc_bin="${CC:-cc}"

"$cc_bin" -std=c99 -Wall -Wextra -Werror \
  -D__UART_CAM_H -include "$test_dir/stubs/Uart_CAM_fake.h" \
  -I"$test_dir/stubs" -I"$module_dir" \
  "$test_dir/test_integration.c" \
  "$module_dir/vision_command.c" \
  "$module_dir/ready_gate.c" \
  "$module_dir/competition_control.c" \
  -o "$test_output"

"$test_output"

"$cc_bin" -std=c99 -Wall -Wextra -Werror -ffunction-sections \
  -D__MOVE_H -D__PID_H -include "$test_dir/stubs/move_fake.h" \
  -I"$test_dir/stubs" \
  "$test_dir/test_balance_recovery.c" \
  "$repo_dir/keil/USER/Module/Board_Device/move.c" \
  "$repo_dir/keil/USER/Math/pid.c" \
  -Wl,--gc-sections -lm -o "$balance_output"

"$balance_output"
