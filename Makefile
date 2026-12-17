CC      := gcc
CFLAGS  := -std=c11 -Wall -Wextra -Wpedantic -Werror -Iinclude -Itests -g
BUILD   := build

CORE_SRCS := src/ring_buffer.c src/protocol.c src/thermal_controller.c

.PHONY: all test sim legacy clean

all: test sim legacy

$(BUILD):
	mkdir -p $(BUILD)

test: $(BUILD)
	$(CC) $(CFLAGS) $(CORE_SRCS) tests/test_main.c -o $(BUILD)/test_runner
	./$(BUILD)/test_runner

sim: $(BUILD)
	$(CC) $(CFLAGS) $(CORE_SRCS) src/main_sim.c -o $(BUILD)/firmware_sim
	./$(BUILD)/firmware_sim

legacy: $(BUILD)
	$(CC) $(CFLAGS) -c src/legacy_controller.c -o $(BUILD)/legacy_controller.o

clean:
	rm -rf $(BUILD)
