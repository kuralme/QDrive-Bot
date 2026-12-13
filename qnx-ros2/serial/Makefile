#
#	Makefile for serial receiver
#

CC       := qcc
TARGET   := serial
SRCS     := serial.c
CFLAGS   := -g -Vgcc_ntoaarch64le -Wall -Wextra
USEMSG   := usemsg

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)
	$(USEMSG) -c -i VERSION="0.1.0" -i DESCRIPTION="UART line receiver" $(TARGET) $(SRCS)

clean:
	rm -f $(TARGET)
