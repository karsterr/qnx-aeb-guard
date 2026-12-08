QCC ?= qcc
ARCH ?= gcc_ntox86_64
CFLAGS := -V$(ARCH) -std=gnu11 -O2 -Wall -Wextra -Iinclude
LDFLAGS_COMMON := -lm
LDFLAGS_GUARD := -lm -lslog2 -lsocket

BUILD_DIR := build
BINS := $(BUILD_DIR)/aeb_guard $(BUILD_DIR)/ai_perception $(BUILD_DIR)/vehicle_sim $(BUILD_DIR)/watchdog_supervisor

.PHONY: all clean ml

all: $(BINS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

ml:
	python3 ml/train_aeb_mlp.py

$(BUILD_DIR)/aeb_guard: src/aeb_guard.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_GUARD)

$(BUILD_DIR)/ai_perception: src/ai_perception.c include/aeb_proto.h include/ai_weights.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

$(BUILD_DIR)/vehicle_sim: src/vehicle_sim.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

$(BUILD_DIR)/watchdog_supervisor: src/watchdog_supervisor.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS_COMMON)

clean:
	rm -rf $(BUILD_DIR)
