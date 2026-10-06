NIMBLE_ROOT ?= $(TOCK_USERLAND_BASE_DIR)/nimble/mynewt-nimble
NIMBLE_PORT_DIR := $(TOCK_USERLAND_BASE_DIR)/nimble/port

NIMBLE_INCLUDES := \
	-I$(NIMBLE_PORT_DIR)/include \
	-I$(NIMBLE_ROOT)/nimble/include \
	-I$(NIMBLE_ROOT)/nimble/host/include \
	-I$(NIMBLE_ROOT)/nimble/host/services/gap/include \
	-I$(NIMBLE_ROOT)/nimble/host/services/gatt/include \
	-I$(NIMBLE_ROOT)/nimble/host/store/config/include \
	-I$(NIMBLE_ROOT)/nimble/host/util/include \
	-I$(NIMBLE_ROOT)/nimble/transport/include \
	-I$(NIMBLE_ROOT)/nimble/transport/common/hci_h4/include \
	-I$(NIMBLE_ROOT)/porting/nimble/include \
	$(NULL)

# NimBLE's security manager needs mbedtls, which this port does not build.
NIMBLE_DEFINES := \
	-DMYNEWT_VAL_BLE_SM_LEGACY=0 \
	-DMYNEWT_VAL_BLE_SM_SC=0 \
	$(NULL)
