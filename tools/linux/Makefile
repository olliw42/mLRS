# mLRS on Linux, one SX1262 on a spidev.
#
#   make
#   build/mlrs-tx --spidev /dev/dln2/spidev-<serial>
#   build/mlrs-rx --spidev /dev/dln2/spidev-<serial>
#
# The SPI clock is 5681818 Hz. dln2-spidev must be loaded with
# max_speed_hz at least that high, or the kernel clamps it.

ROOT := ../..
BUILD := build

CXX := g++
CC := gcc
CPPFLAGS := -DMLRS_LINUX -I$(ROOT)/mLRS/Common/thirdparty/monocypher/src
CXXFLAGS := -std=c++17 -O2 -Wall -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -fpermissive -D_Static_assert=static_assert -pthread -MMD -MP
CFLAGS := -O2 -Wall
LDFLAGS := -pthread

COMMON := \
	$(ROOT)/mLRS/Common/channel_order.cpp \
	$(ROOT)/mLRS/Common/common_stats.cpp \
	$(ROOT)/mLRS/Common/common_types.cpp \
	$(ROOT)/mLRS/Common/setup_types.cpp \
	$(ROOT)/mLRS/Common/diversity.cpp \
	$(ROOT)/mLRS/Common/fhss.cpp \
	$(ROOT)/mLRS/Common/link_types.cpp \
	$(ROOT)/mLRS/Common/lq_counter.cpp \
	$(ROOT)/mLRS/Common/libs/filters.cpp \
	$(ROOT)/mLRS/Common/libs/utils.cpp \
	$(ROOT)/mLRS/Common/crypto.cpp \
	$(ROOT)/mLRS/Common/while.cpp \
	$(ROOT)/mLRS/modules/sx12xx-lib/src/sx126x.cpp \
	$(ROOT)/mLRS/modules/stm32ll-lib/src/stdstm32.c \
	$(ROOT)/mLRS/Common/thirdparty/monocypher/src/monocypher.c \
	$(ROOT)/mLRS/Common/hal/linux/linux-sock.c

TX_SRC := $(ROOT)/mLRS/CommonTx/mlrs-tx.cpp $(ROOT)/mLRS/CommonTx/tasks.cpp \
	$(ROOT)/mLRS/CommonTx/config_id.cpp $(ROOT)/mLRS/CommonTx/in.cpp $(COMMON)
RX_SRC := $(ROOT)/mLRS/CommonRx/mlrs-rx.cpp $(ROOT)/mLRS/CommonRx/out.cpp $(COMMON)

TX_OBJ := $(patsubst $(ROOT)/%,$(BUILD)/tx/%,$(TX_SRC:.cpp=.o))
TX_OBJ := $(TX_OBJ:.c=.o)
RX_OBJ := $(patsubst $(ROOT)/%,$(BUILD)/rx/%,$(RX_SRC:.cpp=.o))
RX_OBJ := $(RX_OBJ:.c=.o)

.PHONY: all clean
all: $(BUILD)/mlrs-tx $(BUILD)/mlrs-rx

$(BUILD)/mlrs-tx: $(TX_OBJ)
	$(CXX) $(LDFLAGS) -o $@ $^

$(BUILD)/mlrs-rx: $(RX_OBJ)
	$(CXX) $(LDFLAGS) -o $@ $^

$(BUILD)/tx/%.o: $(ROOT)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) -DTX_LINUX_SX1262 $(CXXFLAGS) -c -o $@ $<

$(BUILD)/rx/%.o: $(ROOT)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) -DRX_LINUX_SX1262 $(CXXFLAGS) -c -o $@ $<

$(BUILD)/tx/%.o: $(ROOT)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) -DTX_LINUX_SX1262 $(CFLAGS) -c -o $@ $<

$(BUILD)/rx/%.o: $(ROOT)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) -DRX_LINUX_SX1262 $(CFLAGS) -c -o $@ $<

clean:
	rm -rf $(BUILD)

-include $(TX_OBJ:.o=.d) $(RX_OBJ:.o=.d)
