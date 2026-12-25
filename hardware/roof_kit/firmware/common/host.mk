# SPDX-License-Identifier: Apache-2.0
ROUNDS ?= 100
TESTS := test_common
test_common_SRCS := tests/test_common.c
include rk.mk

$(BUILD)/host/peer: $(PROTO)/tests/peer.c $(COMMON_SRCS) $(wildcard $(PROTO)/tests/*.h $(PROTO)/c/*.h $(COMMON)/include/*.h)
	@mkdir -p $(@D)
	$(HOSTCC) $(HOSTCFLAGS) -I$(PROTO)/tests $< $(COMMON_SRCS) -o $@

.PHONY: run-protocol run-gen
run-protocol: $(BUILD)/host/peer
	python3 $(PROTO)/tests/test_protocol.py $< $(ROUNDS)
	$< fuzz 200000
run-gen:
	python3 $(COMMON)/tests/test_gen_pins.py
test: run-protocol run-gen
