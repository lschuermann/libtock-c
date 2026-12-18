# Makefile for user application

# Specify this directory relative to the current application.
TOCK_USERLAND_BASE_DIR = ../../..

# Which files to compile.
C_SRCS := $(wildcard *.c)

# The u8g2 screen buffers take 2 KiB of the heap.
APP_HEAP_SIZE := 4096

EXTERN_LIBS += $(TOCK_USERLAND_BASE_DIR)/u8g2
EXTERN_LIBS += ../libclicker

# Include userland master makefile. Contains rules and flags for actually
# building the application.
include $(TOCK_USERLAND_BASE_DIR)/AppMakefile.mk
