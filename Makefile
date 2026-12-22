ARCH := -march=armv6k -mtune=mpcore -mfloat-abi=hard -mtp=soft
CC := $(DEVKITARM)/bin/arm-none-eabi-gcc
CTRU := $(DEVKITPRO)/libctru

all: turbopitch.cia
turbopitch.elf: source/main.c
	$(CC) $(ARCH) -O2 -mword-relocations -D__3DS__ -I$(CTRU)/include $< -specs=3dsx.specs $(ARCH) -L$(CTRU)/lib -lcitro2d -lcitro3d -lctru -lm -o $@
icon.smdh:
	$(DEVKITPRO)/tools/bin/smdhtool --create "Turbo Pitch" "Rocket-car football" "Homebrew" $(CTRU)/default_icon.png $@
turbopitch.cia: turbopitch.elf icon.smdh app.rsf
	./makerom -f cia -o $@ -elf turbopitch.elf -rsf app.rsf -icon icon.smdh -exefslogo -target t
