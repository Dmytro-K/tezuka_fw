# Host tests of iqnetd and iqnet_tx against a simulated board, no hardware:
#   make check
IQNET_INC ?= ../../iqnet-kmod/src
TX_DIR ?= ../../../app/iqnet_tx
BUILD ?= ../../../build/iqnetd-test

CC ?= cc
CFLAGS ?= -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined
override CFLAGS += -std=gnu11 -Wall -Wextra -I$(IQNET_INC)
HDRS = $(IQNET_INC)/iqnet_proto.h $(IQNET_INC)/iqnet_uapi.h

BINS = $(addprefix $(BUILD)/,iqnetd iqnet_tx fake_iqnet.so test_iqnetd)

all: $(BINS)

check: $(BINS)
	$(BUILD)/test_iqnetd $(BUILD)

$(BUILD)/iqnetd: ../src/iqnetd.c
$(BUILD)/iqnet_tx: $(TX_DIR)/iqnet_tx.c
$(BUILD)/test_iqnetd: test_iqnetd.c
$(BINS): $(HDRS) | $(BUILD)

$(BUILD)/iqnetd $(BUILD)/iqnet_tx $(BUILD)/test_iqnetd:
	$(CC) $(CFLAGS) -o $@ $(filter %.c,$^) $(LDFLAGS) -lm

# preloaded, so not instrumented: the sanitizer runtime has to come first
$(BUILD)/fake_iqnet.so: fake_iqnet.c
	$(CC) -O2 -g -std=gnu11 -Wall -Wextra -I$(IQNET_INC) -fPIC -shared -o $@ $< -ldl -lpthread

$(BUILD):
	mkdir -p $@

clean:
	$(RM) -r $(BUILD)

.PHONY: all check clean
