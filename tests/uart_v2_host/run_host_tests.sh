#!/bin/sh
set -eu

test_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_dir=$(CDPATH= cd -- "$test_dir/../.." && pwd)
module_dir="$repo_dir/keil/USER/Module/Board_Driver"
test_output="${TMPDIR:-/tmp}/nuedc_uart_v2_host_test"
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
