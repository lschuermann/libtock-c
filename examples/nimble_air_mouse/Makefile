TOCK_USERLAND_BASE_DIR = ../..

C_SRCS := $(wildcard *.c)

EXTERN_LIBS += $(TOCK_USERLAND_BASE_DIR)/nimble
EXTERN_LIBS += $(TOCK_USERLAND_BASE_DIR)/u8g2

STACK_SIZE = 8192
# The u8g2 screen buffers take 2 KiB of the heap.
APP_HEAP_SIZE = 20480

include $(TOCK_USERLAND_BASE_DIR)/AppMakefile.mk
