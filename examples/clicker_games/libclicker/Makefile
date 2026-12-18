# Shared code of the slide clicker games. Built as a library, so that each
# game links it in like `u8g2`: add it to the game's EXTERN_LIBS.

# Base folder definitions
TOCK_USERLAND_BASE_DIR ?= ../../..
LIBNAME := libclicker
$(LIBNAME)_DIR := $(TOCK_USERLAND_BASE_DIR)/examples/clicker_games/$(LIBNAME)

# List all C and Assembly files
$(LIBNAME)_SRCS := $($(LIBNAME)_DIR)/clicker.c

# Need libtock and u8g2 headers
include $(TOCK_USERLAND_BASE_DIR)/u8g2/Makefile.version
override CPPFLAGS += -I$(TOCK_USERLAND_BASE_DIR)
override CPPFLAGS += -I$(TOCK_USERLAND_BASE_DIR)/libtock
override CPPFLAGS += -I$(U8G2_LIB_DIR) -I$(U8G2_SRC_DIR)/csrc
override CPPFLAGS += -I$($(LIBNAME)_DIR)/include

# Include the rules to build the library.
include $(TOCK_USERLAND_BASE_DIR)/TockLibrary.mk
