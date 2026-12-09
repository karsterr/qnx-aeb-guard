QCC ?= qcc
ARCH ?= gcc_ntox86_64
CFLAGS := -V$(ARCH) -std=gnu11 -O2 -Wall -Wextra -Iinclude
LDFLAGS_COMMON := -lm
LDFLAGS_GUARD := -lm -lslog2 -lsocket

HOST_CC ?= gcc
HOST_SANITIZE ?= -fsanitize=address,undefined
HOST_TEST_CFLAGS := -std=c99 -O2 -Wall -Wextra -Werror $(HOST_SANITIZE) -fno-omit-frame-pointer -Iinclude

BUILD_DIR := build
BINS := $(BUILD_DIR)/aeb_guard $(BUILD_DIR)/ai_perception $(BUILD_DIR)/vehicle_sim $(BUILD_DIR)/watchdog_supervisor
HOST_TEST_BIN := $(BUILD_DIR)/test_aeb_safety

.PHONY: all clean ml test-host

all: $(BINS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

ml:
	python3 ml/train_aeb_mlp.py

$(BUILD_DIR)/aeb_guard: src/aeb_guard.c src/aeb_safety_core.c include/aeb_proto.h include/aeb_safety_core.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) src/aeb_guard.c src/aeb_safety_core.c -o $@ $(LDFLAGS_GUARD)

$(BUILD_DIR)/ai_perception: src/ai_perception.c include/aeb_proto.h include/aeb_mlp.h include/ai_weights.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

$(BUILD_DIR)/vehicle_sim: src/vehicle_sim.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

$(BUILD_DIR)/watchdog_supervisor: src/watchdog_supervisor.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

$(HOST_TEST_BIN): tests/test_aeb_safety.c src/aeb_safety_core.c include/aeb_proto.h include/aeb_safety_core.h include/aeb_mlp.h include/ai_weights.h | $(BUILD_DIR)
	$(HOST_CC) $(HOST_TEST_CFLAGS) tests/test_aeb_safety.c src/aeb_safety_core.c -o $@ -lm

test-host: $(HOST_TEST_BIN)
	./$(HOST_TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)
