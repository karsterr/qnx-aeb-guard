QCC ?= qcc
ARCH ?= gcc_ntox86_64
CFLAGS := -V$(ARCH) -std=gnu11 -O2 -Wall -Wextra -Iinclude
LDFLAGS := -lm -lslog2

BUILD_DIR := build

.PHONY: all clean deploy

all: $(BUILD_DIR)/aeb_guard

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/aeb_guard: src/aeb_guard.c include/aeb_proto.h | $(BUILD_DIR)
	$(QCC) $(CFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -rf $(BUILD_DIR)
