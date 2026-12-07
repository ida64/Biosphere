ifeq ($(strip $(DEVKITPRO)),)
$(error "Please set DEVKITPRO in your environment. export DEVKITPRO=<path to>/devkitpro")
endif

include $(DEVKITPRO)/devkitA64/base_tools

# GUEST_PLATFORM=qemu: for run_qemu_test.py, loaded through semihosting (test_kernel.bin).
# GUEST_PLATFORM=tegra: for running as the first secondary guest on the Switch (test_kernel_tegra.bin, to be put in
# sdmc:/atmosphere/thermosphere/ as guest1.bin), where the hypervisor starts it at the start of its RAM + 1MB.
GUEST_PLATFORM	?=	qemu
ifeq ($(GUEST_PLATFORM), tegra)
TARGET			:=	test_kernel_tegra
PLATFORM_FLAGS	:=	-DGUEST_PLATFORM_TEGRA
LOAD_ADDRESS	:=	0x80100000
else
TARGET			:=	test_kernel
PLATFORM_FLAGS	:=
LOAD_ADDRESS	:=	0x60100000
endif

# Note: no FP/SIMD (the guest never enables it), no outline atomics (there's no libgcc to link against)
CFLAGS	:=	-g -O2 -Wall -Werror -ffreestanding -fno-stack-protector -fno-asynchronous-unwind-tables \
			-march=armv8-a -mtune=cortex-a57 -mgeneral-regs-only -mno-outline-atomics -std=gnu11 $(PLATFORM_FLAGS)
LDFLAGS	:=	-nostdlib -nostartfiles -static -Wl,-T,linker.ld -Wl,--defsym=LOAD_ADDRESS=$(LOAD_ADDRESS) \
			-Wl,--build-id=none -Wl,--no-warn-rwx-segments

.PHONY: all clean

all: $(TARGET).bin

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -S -O binary $< $@

$(TARGET).elf: start.$(TARGET).o main.$(TARGET).o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) start.$(TARGET).o main.$(TARGET).o -o $@

start.$(TARGET).o: start.s
	$(CC) $(CFLAGS) -x assembler-with-cpp -c $< -o $@

main.$(TARGET).o: main.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	@rm -f *.o *.elf test_kernel.bin test_kernel_tegra.bin
