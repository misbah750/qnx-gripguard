# QNX SDP 8.0 build (verified with SDP 8.0, q++ gcc 12.2.0, x86_64 QEMU target; see docs/qnx-qemu-wsl2.md).
#   source ~/qnx800/qnxsdp-env.sh
#   make                    # x86_64 target (QEMU / VMware image)
#   make ARCH=aarch64le     # Raspberry Pi 4/5 (QNX Everywhere QSTI)
#   make test               # unit tests for the target (run them on the target)
ARCH     ?= x86_64
CXX      := q++
VARIANT  := -Vgcc_nto$(ARCH)
CXXFLAGS := $(VARIANT) -std=gnu++14 -O2 -Wall -Wextra -Iinclude
LDLIBS   := -lsocket
OUT      := build-$(ARCH)

CORE := types config protocol validator envelope estimator governor state_machine monitor guardian platform runtime_common
CORE_OBJS := $(addprefix $(OUT)/,$(addsuffix .o,$(CORE)))

all: $(OUT)/gripguard $(OUT)/gg_tests

$(OUT)/%.o: src/%.cpp | $(OUT)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OUT)/main_qnx.o: src/main_qnx.cpp | $(OUT)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OUT)/test_main.o: tests/test_main.cpp | $(OUT)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OUT)/gripguard: $(CORE_OBJS) $(OUT)/main_qnx.o
	$(CXX) $(VARIANT) $^ -o $@ $(LDLIBS)

$(OUT)/gg_tests: $(CORE_OBJS) $(OUT)/test_main.o
	$(CXX) $(VARIANT) $^ -o $@ $(LDLIBS)

$(OUT):
	mkdir -p $(OUT)

test: $(OUT)/gg_tests

clean:
	rm -rf build-x86_64 build-aarch64le

.PHONY: all test clean
