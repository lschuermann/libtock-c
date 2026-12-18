# Included by the apps that use this library.

LIBCLICKER_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))

# Rebuild the library when its sources change, not only when it is missing.
$(foreach arch,$(TOCK_ARCHS),$(LIBCLICKER_DIR)/build/$(arch)/libclicker.a): \
  $(wildcard $(LIBCLICKER_DIR)/*.c $(LIBCLICKER_DIR)/include/*.h)
