#
#	Makefile for serial receiver
#

CC              := qcc
CFLAGS          := -g -Vgcc_ntoaarch64le -Wall -Wextra
LDFLAGS_JOYREAD := -lhiddi
USEMSG          := usemsg

.PHONY: all clean

all: serial joyread

serial: serial.c
	$(CC) $(CFLAGS) $< -o $@
	$(USEMSG) -c -i VERSION="0.1.0" -i DESCRIPTION="QNX UART telemetry and cmd_vel bridge" $@ $<

joyread: joyread.c
	$(CC) $(CFLAGS) $< $(LDFLAGS_JOYREAD) -o $@
	$(USEMSG) -c -i VERSION="0.1.0" -i DESCRIPTION="Test F710 HID reports via hiddi" $@ $<

clean:
	rm -f serial joyread
