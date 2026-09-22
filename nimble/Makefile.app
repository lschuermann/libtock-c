include $(TOCK_USERLAND_BASE_DIR)/nimble/nimble.mk
override CPPFLAGS += $(NIMBLE_INCLUDES) $(NIMBLE_DEFINES)
