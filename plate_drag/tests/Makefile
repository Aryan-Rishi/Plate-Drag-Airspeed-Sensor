# Host build of drag_core: unit tests, plus the shared library that
# tools/simulate.py loads through ctypes.  Same warning flags as the firmware.
CORE   := ../firmware/lib/core
CFLAGS := -std=c99 -O2 -Wall -Wextra -Wdouble-promotion -I$(CORE)

UNAME := $(shell uname)
ifeq ($(UNAME),Darwin)
  SHLIB := libdragcore.dylib
  SHFLAGS := -dynamiclib
else
  SHLIB := libdragcore.so
  SHFLAGS := -shared -fPIC
endif

all: test $(SHLIB)

# printf promotes floats to double, so the tests turn that warning off
test_core: test_core.c $(CORE)/drag_core.c $(CORE)/drag_core.h
	$(CC) $(CFLAGS) -Wno-double-promotion -o $@ test_core.c $(CORE)/drag_core.c -lm

test: test_core
	./test_core

# shared library used by tools/simulate.py through ctypes
$(SHLIB): $(CORE)/drag_core.c $(CORE)/drag_core.h sim_shim.c
	$(CC) $(CFLAGS) $(SHFLAGS) -o $@ $(CORE)/drag_core.c sim_shim.c -lm

clean:
	rm -f test_core libdragcore.*

.PHONY: all test clean
