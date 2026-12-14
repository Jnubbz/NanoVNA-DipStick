# DipStick for the NanoVNA-F V2 (Artery AT32F403A). Bare metal: needs only arm-none-eabi-gcc.
#   make            -> build/NanoVNA-FV2_DipStick-$(VERSION).bin         (Rev.D)
#   make REVC=1     -> build/NanoVNA-FV2-RevC_DipStick-$(VERSION).bin    (Rev.C)
#   make V3=1       -> build/NanoVNA-FV3_DipStick-$(V3VERSION).bin        (NanoVNA-F V3: has run on one real unit so far)
# To install: rename the file to update.bin, power on holding the middle key, copy it to the drive
# that appears, power off and on. (The unit's bootloader only looks for a file called update.bin.)
CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size
DEFS    = -DDT_V2 -DDT_FV2 -DDT_SCALE2=3
BOARD   = FV2
LD      = link.ld
ifneq ($(V3),1)
DEFS   += -DDT_2PORT                # PORT 2 tests (Choke Check, Balun Check, Loss / Gain, Filter Check): F V2 only
DEFS   += -DDT_SHOT                 # screenshots to the update drive (shot.c): its chip is wired as callsign.txt reads it
endif
ifeq ($(REVC),1)
DEFS   += -DDT_FV2_REVC
BOARD   = FV2-RevC
LD      = link_revc.ld
# Rev.C has 176 KB for the program: with the PORT 2 tests the screens and menus (dipstick.c, which
# takes in dt_ui.c, and dt_screens.c) are built for size. The signal path (rf.c), the drawing
# (dt_gfx.c) and the hardware (hw.c) stay -O2, as on Rev.D.
ifneq ($(V3),1)
SMALL   = dipstick.c ../vna_modules/dt_screens.c
endif
endif
RF      = rf.c
CFLAGS  = -mcpu=cortex-m3 -mthumb -O2 -ffunction-sections -fdata-sections -fno-strict-aliasing \
          -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -Wno-unused-variable -std=gnu11 $(DEFS) -I. -I.. -I../vna_modules
LDFLAGS = -T $(LD) -nostartfiles -Wl,--gc-sections -specs=nano.specs -specs=nosys.specs
SRCS    = dipstick.c hw.c $(RF) startup.c dt_fonts_x15.c ../vna_modules/dt_screens.c ../vna_modules/dt_gfx.c
VERSION = V0.17-2P.3
OUT     = build/NanoVNA-$(BOARD)_DipStick-$(VERSION)
V3VERSION = V0.2
ifeq ($(V3),1)
DEFS   += -DDT_FV3
LD      = link_v3.ld
RF      = rf_v3.c
OUT     = build/NanoVNA-FV3_DipStick-$(V3VERSION)
endif

all: $(OUT).bin
$(OUT).elf: $(SRCS) callsign.c shot.c hw.h rf.h otm8009a_init.h lcd_panels.h $(LD) ../vna_modules/dt_ui.c ../vna_modules/dt_analyzer.c ../vna_modules/dt_twoport.h ../vna_modules/dt_tpengine.c ../vna_modules/dt_screens.h
	@mkdir -p build
ifneq ($(SMALL),)
	$(CC) $(CFLAGS) -Os -c dipstick.c -o build/small_dipstick.o
	$(CC) $(CFLAGS) -Os -c ../vna_modules/dt_screens.c -o build/small_dt_screens.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(filter-out $(SMALL),$(SRCS)) build/small_dipstick.o build/small_dt_screens.o -lm
else
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(SRCS) -lm
endif
$(OUT).bin: $(OUT).elf
	$(OBJCOPY) -O binary $< $@
	$(SIZE) $<
# The V3 tuning code on a PC: build/v3check <1 = LMX type, 0 = MAX type> <Hz or "init"> prints what it would send
v3check: rf_v3.c rf.h
	@mkdir -p build
	cc -O1 -Wall -DV3_TEST -I. -o build/v3check rf_v3.c -lm
clean:
	rm -rf build
