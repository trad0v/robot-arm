# make fetch             get the libraries (once)
# make -j4               build everything
# make -j4 -O check      tests that need only a compiler and QEMU
# make -j4 -O acceptance the firmware against real ROS 2 (first source ROS 2 Jazzy and ros_ws/install, see PLAN.md)
P := third_party/pico-ros
Z := $(P)/thirdparty/zenoh-pico
U := $(P)/thirdparty/Micro-CDR
ROS_PYTHON ?= python3
# Your own arm: take the # off the last of these lines, and give its four lengths in metres (see arm/arm.c) and its speed (up to 1).
# `make check-my-arm` then tests this arm. It says so if the arm needs a larger R_MIN (-DR_MIN=0.10f), as with links of very different
# lengths. Also add $(MY_ARM) to the compiler line of your board, or its firmware stays the one for the example arm, at full speed.
# Write the numbers here, not on the command line: only a change of this file compiles the board again.
# The emulated boards and the simulators keep the example arm, because their tests need it. Bazel does not read this line.
# MY_ARM := -DBASE_H=0.224f -DL1=0.135f -DL2=0.130f -DTOOL=0.109f -DSPEED=0.25f

# ---- one compiler line per variant ----
ARM := arm-none-eabi-gcc -mthumb -Os -ffunction-sections -fdata-sections
M4F := $(ARM) -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard
# link-time optimisation makes it fit the 64 KB of an STM32F103C8
CC_m3   := $(ARM) -flto=auto -mcpu=cortex-m3 -DCPU_HZ=25000000u -DPORT_POOL_BYTES=11264u
CC_m4f  := $(M4F) -DCPU_HZ=25000000u
CC_m33  := $(ARM) -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -DCPU_HZ=20000000u -DUART1_BASE=0x50201000u -DUART1_IRQ=35
CC_f405 := $(M4F) -DCPU_HZ=168000000u -DEMULATED          # leave EMULATED out for a real board: its file then says what is missing
CC_pc   := gcc -g -O1 -ffunction-sections -fdata-sections -Wl,--gc-sections -fsanitize=address,undefined -fno-sanitize-recover=all -DCPU_HZ=1u -DPORT_POOL_BYTES=49152u
LD_m3   := boards/mps2/f103c8.ld
LD_m4f  := boards/mps2/f103cb.ld
LD_m33  := boards/mps2/h503.ld
LD_f405 := boards/stm32f405/f405.ld
BOARD_m3   := core/rt boards/mps2/board
BOARD_m4f  := core/rt boards/mps2/board
BOARD_m33  := core/rt boards/mps2/board
BOARD_f405 := core/rt boards/stm32f405/board
BOARD_pc   := boards/pc/board
CHIPS := m3 m4f m33 f405
VARIANTS := $(CHIPS) pc
ifneq ($(MY_ARM),)
$(if $(findstring -DSPEED=,$(MY_ARM)),,$(error MY_ARM needs -DSPEED=, or the arm moves at full speed))
$(if $(findstring $(MY_ARM),$(foreach v,$(VARIANTS),$(CC_$(v)))),,$(warning No compiler line has $$(MY_ARM) yet: every firmware is for the example arm, at full speed))
endif

# ---- what goes in ----
INC := -Icore -Iarm -Iros -Iport -Iboards -isystem $(P)/src -isystem $(Z)/include -isystem $(U)/include -isystem $(P)/thirdparty/config
# _ZP_EXECUTOR_MAX_NUM_FUTURES must equal Z_RUNTIME_MAX_TASKS in port/zenoh_generic_config.h, or connecting never returns
DEF := -std=gnu11 -DZENOH_GENERIC -DZENOH_LOG_LEVEL=0 -D_ZP_EXECUTOR_MAX_NUM_FUTURES=8 -DNDEBUG
STRICT := -Wall -Wextra -Wno-override-init -Werror=incompatible-pointer-types -Werror=implicit-function-declaration
APP := arm/arm ros/pick_action port/port app/main test/sim
# all of zenoh-pico except its operating-system layers and its serial framing, which port/port.c replaces
LIBS := $(P)/src/picoros $(Z)/src/system/common/platform $(patsubst %.c,%,$(shell find $(U)/src -name '*.c' 2>/dev/null) \
        $(filter-out $(Z)/src/system/% %/serial_protocol.c,$(shell find $(Z)/src -name '*.c' 2>/dev/null)))

all: $(VARIANTS:%=build/%/arm.elf) build/m3/stress.elf build/m3/speed.elf build/m4f/speed.elf build/frame_test build/arm_test build/pc/action_test.elf
	@arm-none-eabi-size $(CHIPS:%=build/%/arm.elf)

comma := ,
define variant
build/$(1)/third_party/%.o: third_party/%.c port/zenoh_generic_platform.h port/zenoh_generic_config.h Makefile
	@mkdir -p $$(@D)
	@$(CC_$(1)) -w $(DEF) $(INC) -c $$< -o $$@
build/$(1)/%.o: %.c $(wildcard core/*.h arm/*.h ros/*.h port/*.h boards/*.h) port/zenoh_generic_config.h Makefile
	@mkdir -p $$(@D)
	@$(CC_$(1)) $(STRICT) $(DEF) $$(INC) -c $$< -o $$@
# core/ and arm/ cannot see a header of ROS or Zenoh
build/$(1)/core/%.o: INC := -Icore
build/$(1)/arm/%.o: INC := -Icore -Iarm
build/$(1)/arm.elf: $(patsubst %,build/$(1)/%.o,$(APP) $(LIBS) $(BOARD_$(1)))
build/$(1)/stress.elf: $(patsubst %,build/$(1)/%.o,test/stress test/fasttick $(BOARD_$(1)))
build/$(1)/speed.elf: $(patsubst %,build/$(1)/%.o,test/speed arm/arm test/sim $(BOARD_$(1)))
build/$(1)/%.elf: $(LD_$(1)) $(if $(LD_$(1)),boards/sections.ld)
	@$(CC_$(1)) $$(filter %.o,$$^) $(if $(LD_$(1)),--specs=nano.specs -nostartfiles -T $(LD_$(1)) -T boards/sections.ld \
	  -Wl$(comma)--gc-sections$(comma)--no-warn-rwx-segments$(comma)-Map=$$@.map) -lm -o $$@
endef
$(foreach v,$(VARIANTS),$(eval $(call variant,$(v))))
# the action server alone: the test includes ros/pick_action.c and stands in for the board and for sending
build/pc/test/action_test.o: ros/pick_action.c
build/pc/action_test.elf: $(patsubst %,build/pc/%.o,test/action_test arm/arm port/port test/sim $(LIBS))

port/zenoh_generic_config.h: port/make_config.py | build/library
	python3 port/make_config.py $(Z)
	@sed 's|.*|/* made from & */|' build/library >> $@
# This header and build/ belong to one library: its commit and our patch, as fetch.sh writes them into .patched. The last line of the
# header names it, and so does build/library. If another library is there now, all that was made with the old one goes, before make
# looks at any date: the date of a restored copy says nothing. Nobody notices changes that you make by hand in the library.
$(shell bash third_party/fetch.sh --check > /dev/null && \
  ! { cmp -s $(P)/.patched build/library && grep -qsFf build/library port/zenoh_generic_config.h; } && \
  rm -rf build/library port/zenoh_generic_config.h build/frame_test $(VARIANTS:%=build/%))
# Without the right library, every build that uses it stops here, also in a folder that was built before this file existed: there, make
# would skip it if it were not phony. The + lets a dry run (make -n) look as well.
.PHONY: build/library
build/library:
	+@bash third_party/fetch.sh --check
	@mkdir -p build; [ -e $@ ] || cp $(P)/.patched $@

# no-sanitize=shift: zenoh-pico's own serial.c, used here as the reference, shifts a byte into the sign bit
build/frame_test: test/frame_test.c port/port.c $(wildcard port/*.h boards/*.h) port/zenoh_generic_config.h Makefile \
                  $(patsubst %,build/pc/%.o,ros/pick_action arm/arm test/sim $(filter-out %/codec/serial,$(LIBS)))
	@mkdir -p build
	@$(CC_pc) -fno-sanitize=shift -w $(DEF) $(INC) $< $(Z)/src/protocol/codec/serial.c $(filter %.o,$^) -lm -o $@

build/arm_test: test/arm_test.c test/sim.c arm/arm.c arm/arm.h core/rt.h Makefile
	@mkdir -p build
	@$(CC_pc) $(STRICT) $(DEF) -Icore -Iarm $(filter %.c,$^) -lm -o $@

build/sample: simulation/sample.c test/sim.c arm/arm.c arm/arm.h core/rt.h Makefile
	@mkdir -p build
	@gcc -std=gnu11 -O2 $(INC) $(filter %.c,$^) -lm -o $@

# ---- tests without ROS ----
# -icount shift=0 makes one instruction last one nanosecond, so results repeat exactly
QEMU := timeout 60 qemu-system-arm -nographic -monitor none -serial null -icount shift=0 -semihosting-config enable=on,target=native
check: check-arm check-action check-frames check-topics check-types check-speed-m3 check-speed-m4f
check-arm: build/arm_test
	@echo "== the arm's know-how"; ./$<
check-action: build/pc/action_test.elf
	@echo "== the action server"; ./$<
check-frames: build/frame_test
	@echo "== serial framing"; timeout 60 ./$<
check-topics: build/m3/stress.elf
	@$(QEMU) -M mps2-an385 -kernel $< > build/stress.txt 2>&1; echo "== topics under stress"; cat build/stress.txt; grep -q '^PASSED' build/stress.txt
check: check-library
.PHONY: check-library
# In a copy of its own. The header is made once, and not again after a new date. If it is from another library, or another library is
# there now, everything goes that was made before, even with a date ahead of the clock. Then an empty and a wrong marker stop make,
# newer and older than everything, and also where the header is from before there was a build/library.
COPY := MAKEFLAGS= make -C build/copy port/zenoh_generic_config.h
check-library: build/library
	@echo "== a library that does not belong to this commit stops make, whatever its date is"
	@rm -rf build/copy; mkdir -p build/copy/port build/copy/$(P); cp Makefile build/copy; cp -p port/make_config.py build/copy/port
	@cp third_party/fetch.sh third_party/changes.patch build/copy/third_party; ln -s "$(CURDIR)/$(P)/thirdparty" build/copy/$(P)
	@cp $(P)/.patched build/copy/$(P); $(COPY) | grep -q make_config
	@touch build/copy/$(P)/.patched; ! $(COPY) | grep make_config
	@for other in header library; do ( cd build/copy; \
	  if [ $$other = header ]; then sed -i 's/made from ./made from another /' port/zenoh_generic_config.h; \
	  else echo >> third_party/changes.patch; echo "$$(cut -d ' ' -f 1 $(P)/.patched) $$(sha256sum < third_party/changes.patch)" > $(P)/.patched; fi; \
	  mkdir -p build/pc; touch -d '1 hour' build/pc/arm.elf port/zenoh_generic_config.h ); \
	  $(COPY) | grep -q make_config && [ ! -e build/copy/build/pc ] || { echo "what another $$other has left is still there"; exit 1; }; done
	@for marker in "" "another commit"; do for date in now 2001-01-01; do \
	  printf "$$marker" > build/copy/$(P)/.patched; touch -d $$date build/copy/$(P)/.patched; \
	  ! $(COPY) > build/copy.txt 2>&1 && grep -q 'not the version' build/copy.txt || { echo "make takes the marker '$$marker' of $$date"; exit 1; }; done; done
	@rm build/copy/build/library; ! $(COPY) > build/copy.txt 2>&1 || { echo "make takes a wrong library in a folder that was built before"; exit 1; }
check-types: port/zenoh_generic_config.h
	@echo "== the F405 board file is not ready for a real board, and says so"
	@$(CC_f405) -UEMULATED $(DEF) $(INC) -c boards/stm32f405/board.c -o /dev/null 2>&1 | grep -m1 -o 'Real board: add.*'
	@echo "== a wrong message type is a compile error"; printf '#include "arm.h"\nvoid f(void) { joints_t j = {0}; pick_cmd_publish(&j); }\n' \
	  | $(CC_m3) $(STRICT) $(DEF) $(INC) -x c -c - -o /dev/null 2>&1 | grep 'error:.*incompatible pointer type'
# gazebo/pick.txt is a recorded pick. The comparison fails when the controller no longer moves like that.
# Columns are mm, N and radians, and compilers differ in the last digit.
check: $(if $(wildcard simulation/sample.c),check-simulators)    # arm-os-plan.md leaves the simulators out
.PHONY: check-simulators
check-simulators: build/sample
	@echo "== the simulators"; python3 simulation/test_bridge.py && python3 gazebo/replay.py --check
	@./$< > build/pick.txt || { echo "the pick in simulation/sample.c does not succeed any more"; exit 1; }
	@paste -d ' ' build/pick.txt gazebo/pick.txt | awk 'NF != 24 || /nan/ { bad = 1 } \
	  { for (i = 1; i <= 12; i++) { d = $$i - $$(i + 12); if (d > 0.01 || d < -0.01) bad = 1 } } \
	  END { print "gazebo/pick.txt is " (bad ? "out of date. If the new motion is right: cp build/pick.txt gazebo/pick.txt" : "up to date"); exit bad }'
check: check-overrun
.PHONY: check-overrun
build/f405/boards/stm32f405/overrun.o: boards/stm32f405/board.c
build/f405/overrun.elf: build/f405/boards/stm32f405/overrun.o build/f405/core/rt.o
check-overrun: build/f405/overrun.elf
	@$(QEMU) -M olimex-stm32-h405 -kernel $< > build/overrun.txt 2>&1; echo "== the F405's serial interrupt when a byte is lost"; cat build/overrun.txt; grep -q '^PASSED' build/overrun.txt
check-speed-m3: build/m3/speed.elf
	@$(QEMU) -M mps2-an385 -kernel $< > build/speed_m3.txt 2>&1; echo "== Cortex-M3"; cat build/speed_m3.txt; grep -q pick_task build/speed_m3.txt
check-speed-m4f: build/m4f/speed.elf
	@$(QEMU) -M mps2-an386 -kernel $< > build/speed_m4f.txt 2>&1; echo "== Cortex-M4F"; cat build/speed_m4f.txt; grep -q pick_task build/speed_m4f.txt
# the same for your own arm. Until you give its numbers: the lengths of the CAD, at half the speed
check-my-arm: TEST_ARM := $(or $(MY_ARM),-DBASE_H=0.224f -DL1=0.135f -DL2=0.130f -DTOOL=0.109f -DSPEED=0.5f)
# and for one with a long hand and a low base. When it lies on the table, its upper arm can stand upright
check-long-hand: TEST_ARM := -DBASE_H=0.105f -DL1=0.158f -DL2=0.150f -DTOOL=0.170f -DSPEED=1.0f
check: check-my-arm check-long-hand
.PHONY: check-my-arm check-long-hand
check-my-arm check-long-hand: check-arm
	@mkdir -p build
	@$(CC_pc) $(STRICT) $(DEF) -Icore -Iarm $(TEST_ARM) test/arm_test.c test/sim.c arm/arm.c -lm -o build/$@
	@echo "== the same with $(TEST_ARM)"; build/$@

# ---- tests with ROS 2 ----
acceptance: $(VARIANTS:%=accept-%)
accept-%: build/%/arm.elf
	@$(ROS_PYTHON) test/acceptance.py $* > build/ros_$*.txt 2>&1; failed=$$?; echo "== $*"; \
	  grep -E "^(PASS|FAIL|board log|ALL|goal|memory|[0-9]+ FAILED|.*Error)" build/ros_$*.txt; exit $$failed

fetch:
	bash third_party/fetch.sh
.PHONY: all check acceptance fetch check-types
.SECONDARY:
