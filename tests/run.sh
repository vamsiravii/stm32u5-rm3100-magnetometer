#!/bin/sh
# Host tests for the non-blocking RM3100 driver: the real driver, HAL
# callback forwarding and test harness, compiled against a simulated RM3100
# behind a fake HAL (tests/mock). No board needed.
# Usage, from the repo root or anywhere:  sh tests/run.sh
set -e
cd "$(dirname "$0")/.."
CC="${CC:-cc}"
SAN="${SAN:--fsanitize=address,undefined}"
"$CC" -std=c11 -Wall -Wextra -g $SAN -Itests/mock -ICore/Inc \
    tests/test_rm3100.c Core/Src/rm3100.c Core/Src/rm3100_hal_callbacks.c \
    Core/Src/rm3100_test.c -o tests/test_rm3100 -lm
ASAN_OPTIONS="${ASAN_OPTIONS:-detect_stack_use_after_return=1}" ./tests/test_rm3100
