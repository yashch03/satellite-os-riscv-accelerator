# ============================================================
# Makefile — Satellite OS (Debris-Avoidance RTOS Simulator)
# ============================================================
CC      = gcc
CFLAGS  = -Wall -Wextra -std=c11 -O2 -Iinclude
LDFLAGS = -lm

SRC_DIR = src
BIN_DIR = bin
OBJ_DIR = build

SRCS = $(SRC_DIR)/main.c      \
       $(SRC_DIR)/physics.c   \
       $(SRC_DIR)/scenario.c  \
       $(SRC_DIR)/runtime.c   \
       $(SRC_DIR)/tasks.c     \
       $(SRC_DIR)/os_core.c   \
       $(SRC_DIR)/ml_activations.c

OBJS = $(patsubst $(SRC_DIR)/%.c, $(OBJ_DIR)/%.o, $(SRCS))
BIN  = $(BIN_DIR)/sat_os

.PHONY: all clean run run-log

all: $(BIN)

$(BIN): $(OBJS) | $(BIN_DIR)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(BIN_DIR):
	mkdir -p $(BIN_DIR)

$(OBJ_DIR):
	mkdir -p $(OBJ_DIR)

run: $(BIN)
	$(BIN) scenarios/conic_scenario_dataset.json

run-log: $(BIN)
	$(BIN) scenarios/conic_scenario_dataset.json > ../../results/conic_scenario_dataset.log 2>&1
	@echo "Output saved to results/conic_scenario_dataset.log"

clean:
	rm -rf $(OBJ_DIR) $(BIN_DIR)
