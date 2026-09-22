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

# Peripheral-only, legacy advertising, no security manager. This matches the
# feature set the kernel locked in with sdc_support_*() before sdc_enable().
NIMBLE_DEFINES := \
	-DMYNEWT_VAL_BLE_ROLE_CENTRAL=0 \
	-DMYNEWT_VAL_BLE_ROLE_OBSERVER=0 \
	-DMYNEWT_VAL_BLE_ROLE_PERIPHERAL=1 \
	-DMYNEWT_VAL_BLE_ROLE_BROADCASTER=1 \
	-DMYNEWT_VAL_BLE_EXT_ADV=0 \
	-DMYNEWT_VAL_BLE_SM_LEGACY=0 \
	-DMYNEWT_VAL_BLE_SM_SC=0 \
	-DMYNEWT_VAL_BLE_MAX_CONNECTIONS=1 \
	-DMYNEWT_VAL_MSYS_1_BLOCK_COUNT=10 \
	$(NULL)
