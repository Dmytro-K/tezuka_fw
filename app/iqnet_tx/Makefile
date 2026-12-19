# iqnet_tx - host-side test transmitter for the iqnet UDP IQ stream.
# Build on the host (Linux x86_64):  make
PROTO_DIR ?= ../../package/iqnet-kmod/src

CC      ?= cc
CFLAGS  ?= -O2
CFLAGS  += -std=gnu11 -Wall -Wextra -I$(PROTO_DIR)
LDFLAGS ?=
LDLIBS  += -lm
PREFIX  ?= /usr/local

TARGET = iqnet_tx

all: $(TARGET)

$(TARGET): $(TARGET).c $(PROTO_DIR)/iqnet_proto.h
	$(CC) $(CFLAGS) $(TARGET).c $(LDFLAGS) -o $@ $(LDLIBS)

install: $(TARGET)
	install -d -m 0755 $(DESTDIR)$(PREFIX)/bin
	install -m 0755 $(TARGET) $(DESTDIR)$(PREFIX)/bin/$(TARGET)

clean:
	$(RM) $(TARGET)

.PHONY: all install clean
