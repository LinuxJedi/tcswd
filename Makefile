CC     ?= cc
CFLAGS ?= -O2 -Wall -Wextra

FTDI_CFLAGS := $(shell pkg-config --cflags libftdi1 2>/dev/null || libftdi1-config --cflags)
FTDI_LIBS   := $(shell pkg-config --libs libftdi1 2>/dev/null || libftdi1-config --libs)

OBJS = main.o swd.o cortexm.o flash.o image.o gdb.o util.o

tcswd: $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(FTDI_LIBS)

%.o: %.c
	$(CC) $(CFLAGS) $(FTDI_CFLAGS) -c -o $@ $<

main.o: cortexm.h flash.h gdb.h image.h swd.h util.h
swd.o: swd.h util.h
cortexm.o: cortexm.h swd.h util.h
flash.o: flash.h cortexm.h image.h swd.h util.h
image.o: image.h util.h
gdb.o: gdb.h cortexm.h flash.h image.h swd.h util.h
util.o: util.h

clean:
	rm -f tcswd $(OBJS)

.PHONY: clean
