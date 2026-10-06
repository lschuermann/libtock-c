TOCK_USERLAND_BASE_DIR ?= ..
LIBNAME := nimble
$(LIBNAME)_DIR := $(TOCK_USERLAND_BASE_DIR)/$(LIBNAME)

include $($(LIBNAME)_DIR)/nimble.mk

NIMBLE_IGNORE := \
	$(NIMBLE_ROOT)/nimble/host/src/ble_gatts_lcl.c \
	$(NIMBLE_ROOT)/porting/nimble/src/hal_timer.c \
	$(NIMBLE_ROOT)/porting/nimble/src/os_cputime.c \
	$(NIMBLE_ROOT)/porting/nimble/src/os_cputime_pwr2.c \
	$(NULL)

$(LIBNAME)_SRCS := \
	$(wildcard $($(LIBNAME)_DIR)/port/*.c) \
	$(filter-out $(NIMBLE_IGNORE), $(wildcard $(NIMBLE_ROOT)/porting/nimble/src/*.c)) \
	$(wildcard $(NIMBLE_ROOT)/nimble/src/*.c) \
	$(filter-out $(NIMBLE_IGNORE), $(wildcard $(NIMBLE_ROOT)/nimble/host/src/*.c)) \
	$(wildcard $(NIMBLE_ROOT)/nimble/host/util/src/*.c) \
	$(wildcard $(NIMBLE_ROOT)/nimble/host/services/gap/src/*.c) \
	$(wildcard $(NIMBLE_ROOT)/nimble/host/services/gatt/src/*.c) \
	$(wildcard $(NIMBLE_ROOT)/nimble/host/store/config/src/*.c) \
	$(wildcard $(NIMBLE_ROOT)/nimble/transport/src/*.c) \
	$(wildcard $(NIMBLE_ROOT)/nimble/transport/common/hci_h4/src/*.c) \
	$(wildcard $(MBEDTLS_ROOT)/library/*.c) \
	$(NULL)

override CPPFLAGS_$(LIBNAME) += $(NIMBLE_INCLUDES) $(NIMBLE_DEFINES) -Wno-error

include $(TOCK_USERLAND_BASE_DIR)/TockLibrary.mk
