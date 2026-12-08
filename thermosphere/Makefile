#---------------------------------------------------------------------------------
.SUFFIXES:
#---------------------------------------------------------------------------------

ifeq ($(strip $(DEVKITPRO)),)
$(error "Please set DEVKITPRO in your environment. export DEVKITPRO=<path to>/devkitpro")
endif

TOPDIR ?= $(CURDIR)
include $(DEVKITPRO)/devkitA64/base_rules

export AMSLIBSDIR := $(TOPDIR)/../libraries

AMSBRANCH := $(shell git symbolic-ref --short HEAD)
AMSHASH = $(shell git rev-parse --short=16 HEAD)
AMSREV := $(AMSBRANCH)-$(shell git rev-parse --short HEAD)

ifneq (, $(strip $(shell git status --porcelain 2>/dev/null)))
    AMSREV := $(AMSREV)-dirty
endif

ifeq ($(PLATFORM), qemu)

export PLATFORM	:= qemu

PLATFORM_SOURCES	:= src/platform/qemu src/drivers/arm
PLATFORM_DEFINES	:= -DPLATFORM_QEMU -DMAX_CORE=4 -DMAX_BCR=6 -DMAX_WCR=4
DEBUGGER			?= 1
BREAK_ON_BOOT		?= 1

else ifeq ($(PLATFORM), tegra-t210-arm-tf)

export PLATFORM := tegra-t210-arm-tf

PLATFORM_SOURCES	:= src/platform/tegra src/drivers/tegra
PLATFORM_DEFINES	:= -DPLATFORM_TEGRA -DPLATFORM_TEGRA_T210_ARM_TF -DMAX_CORE=4 -DMAX_BCR=6 -DMAX_WCR=4
DEBUGGER			?= 1
BREAK_ON_BOOT		?= 0

else

export PLATFORM	:= tegra-t210-nintendo

PLATFORM_SOURCES	:= src/platform/tegra src/drivers/tegra
PLATFORM_DEFINES	:= -DPLATFORM_TEGRA -DPLATFORM_TEGRA_T210_NINTENDO -DMAX_CORE=4 -DMAX_BCR=6 -DMAX_WCR=4 \
						-DATMOSPHERE_IS_THERMOSPHERE -DATMOSPHERE_BOARD_NINTENDO_NX
# The debugger's UART (UART-C) is the one the console talks to the left Joy-Con with
DEBUGGER			?= 0
BREAK_ON_BOOT		?= 0
# Devices can't reach the memory set aside for us but its last part, the DMA window (see src/hvisor_boot_info.hpp)
DMA_WINDOW_SIZE		?= 0x800000

# Atmosphère's SD card driver, as fusee and exosphere use it (see src/platform/tegra/hvisor_sd_card.hpp): only
# what the SD card port needs. Its MMC and game card ports, and what Horizon needs (pcv, card detection), are left out.
SDMMC_SOURCE_DIR	:= $(AMSLIBSDIR)/libvapours/source/sdmmc
LIBRARY_SOURCES		:= $(addprefix $(SDMMC_SOURCE_DIR)/, \
						sdmmc_common.cpp \
						sdmmc_sd_card.cpp \
						impl/sdmmc_base_device_accessor.cpp \
						impl/sdmmc_sd_card_device_accessor.cpp \
						impl/sdmmc_sd_host_standard_controller.cpp \
						impl/sdmmc_sdmmc_controller.board.nintendo_nx.cpp \
						impl/sdmmc_clock_reset_controller.board.nintendo_nx.cpp \
						impl/sdmmc_clock_reset_controller.reg.board.nintendo_nx.cpp \
						impl/sdmmc_io_impl.board.nintendo_nx.cpp \
						impl/sdmmc_timer.cpp)
# For the port glue, which has to see the driver's internals
LIBRARY_INCLUDES	:= $(AMSLIBSDIR)/libvapours/source

endif

# SD_SELFTEST=1 (consoles only): on boot, before Horizon starts, read the beginning of the SD card and log how it went;
# once switched on (config items 65108 on), on Horizon's way to deep sleep, at its last step, wake the card Horizon put
# to sleep, read it and put it back to sleep;
# on wake, log the state of the card's hardware (see src/platform/tegra/hvisor_sd_card.hpp). All read only; the live
# tests (config items, see src/traps/hvisor_traps_smc.cpp) are in as well, some of which write into the swap file.
# SD_SELFTEST=2: log the state of the SD card's hardware instead, touching nothing.
SD_SELFTEST			?= 0
DMA_WINDOW_SIZE		?= 0
ifneq ($(SD_SELFTEST),0)
ifneq ($(PLATFORM),tegra-t210-nintendo)
$(error SD_SELFTEST needs PLATFORM=tegra-t210-nintendo)
endif
endif

# Number of guests: the primary one, which gets the hardware, plus the secondary ones.
# DEBUGGER=1: GDB stub on the platform's debug UART, which the primary guest then can't use.
# BREAK_ON_BOOT=1: don't start the guests until a debugger is attached and tells us to.
# SCREEN_LOG=1: debugging aid for consoles, see src/platform/tegra/hvisor_platform_tegra_screen_log.hpp
# Note: object files don't depend on these, clean when changing them.
NUM_GUESTS	?=	1
SCREEN_LOG	?=	0
# RAM of each secondary guest, set aside by the boot chain on platforms where it does that (see src/hvisor_boot_info.hpp)
SECONDARY_GUEST_MEMORY_SIZE	?=	0x4000000
# For testing: have the hypervisor move itself there on boot, as it does when its loader tells it to
TEST_LOAD_ADDRESS	?=	0
# BOOT_WATCH=1 (SD_SELFTEST builds, consoles): coldboot hang watch, see HotSwap::WatchColdboot. A boot the host doesn't
# say is up (config item 65130, the boot benchmark does) has its log saved to the SD card and the console reset.
BOOT_WATCH	?=	0

# Where we live in memory: by default, at the fixed addresses of the platform. On the console, we move to memory
# the boot chain sets aside at the top of DRAM (see src/hvisor_boot_info.hpp), which survives deep sleep and is
# out of every guest's reach.
export MEMORY_LAYOUT	:= $(PLATFORM)
ifeq ($(PLATFORM), tegra-t210-nintendo)
export MEMORY_LAYOUT	:= tegra-t210-nintendo-reserved
endif

ifeq ($(BREAK_ON_BOOT)-$(DEBUGGER), 1-0)
$(error BREAK_ON_BOOT=1 needs DEBUGGER=1)
endif

#---------------------------------------------------------------------------------
# TARGET is the name of the output
# BUILD is the directory where object files & intermediate files will be placed
# SOURCES is a list of directories containing source code
# DATA is a list of directories containing data files
# INCLUDES is a list of directories containing header files
#---------------------------------------------------------------------------------
TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	src src/libc src/cpu src/traps src/gdb $(PLATFORM_SOURCES)
DATA		:=	data
INCLUDES	:=

#---------------------------------------------------------------------------------
# options for code generation
#---------------------------------------------------------------------------------
# Note: -ffixed-x18 and -mgeneral-regs-only are very important and must be enabled
ARCH	:=	-march=armv8-a -mtune=cortex-a57 -mgeneral-regs-only -ffixed-x18 -Wno-psabi
DEFINES	:=	-DATMOSPHERE -DATMOSPHERE_ARCH_ARM64 $(PLATFORM_DEFINES) -DMAX_GUEST=$(NUM_GUESTS) \
			-DTHERMOSPHERE_DEBUGGER=$(DEBUGGER) -DTHERMOSPHERE_BREAK_ON_BOOT=$(BREAK_ON_BOOT) \
			-DTHERMOSPHERE_SCREEN_LOG=$(SCREEN_LOG) -DTHERMOSPHERE_TEST_LOAD_ADDRESS=$(TEST_LOAD_ADDRESS) \
			-DTHERMOSPHERE_SECONDARY_GUEST_MEMORY_SIZE=$(SECONDARY_GUEST_MEMORY_SIZE) \
			-DTHERMOSPHERE_DMA_WINDOW_SIZE=$(DMA_WINDOW_SIZE) -DTHERMOSPHERE_SD_SELFTEST=$(SD_SELFTEST) \
			-DTHERMOSPHERE_BOOT_WATCH=$(BOOT_WATCH)
CFLAGS	:= \
	-g \
	-fmacro-prefix-map=$(TOPDIR)/src/= \
	-Os \
	-ffunction-sections \
	-fdata-sections \
	-fomit-frame-pointer \
	-fno-asynchronous-unwind-tables \
	-fno-unwind-tables \
	-fno-stack-protector \
	-fstrict-volatile-bitfields \
	-Wall \
	-Werror \
	-Wno-main \
	$(ARCH) $(DEFINES)

export CXXWRAPS := -Wl,--wrap,__cxa_pure_virtual \
	-Wl,--wrap,__cxa_throw \
	-Wl,--wrap,__cxa_rethrow \
	-Wl,--wrap,__cxa_allocate_exception \
	-Wl,--wrap,__cxa_free_exception \
	-Wl,--wrap,__cxa_begin_catch \
	-Wl,--wrap,__cxa_end_catch \
	-Wl,--wrap,__cxa_call_unexpected \
	-Wl,--wrap,__cxa_call_terminate \
	-Wl,--wrap,__gxx_personality_v0 \
	-Wl,--wrap,_Unwind_Resume \
	-Wl,--wrap,_Unwind_Resume \
	-Wl,--wrap,_ZSt19__throw_logic_errorPKc \
	-Wl,--wrap,_ZSt20__throw_length_errorPKc \
	-Wl,--wrap,_ZNSt11logic_errorC2EPKc

CFLAGS	+=	$(INCLUDE) 
CXXFLAGS	:= $(CFLAGS) -fno-rtti -fno-exceptions -std=gnu++23 -Wno-invalid-offsetof
CFLAGS	+=  -std=gnu11

ASFLAGS	:=	-g $(ARCH) $(DEFINES)
LDFLAGS	=	-specs=$(TOPDIR)/linker.specs -nostartfiles -nostdlib -g $(ARCH) $(CXXWRAPS) -Wl,-Map,$(notdir $*.map)

# Note: no libgcc on purpose, its helpers are free to use the FP/SIMD registers. See src/libc/popcount.s
LIBS	:=

#---------------------------------------------------------------------------------
# list of directories containing libraries, this must be the top level containing
# include and lib
#---------------------------------------------------------------------------------
LIBDIRS	:= $(AMSLIBSDIR)/libvapours


#---------------------------------------------------------------------------------
# no real need to edit anything past this point unless you need to add additional
# rules for different file extensions
#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/$(TARGET)
export TOPDIR	:=	$(CURDIR)

export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir)) \
			$(foreach dir,$(DATA),$(CURDIR)/$(dir)) \
			$(sort $(dir $(LIBRARY_SOURCES)))

export DEPSDIR	:=	$(CURDIR)/$(BUILD)

CFILES		:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp))) $(notdir $(LIBRARY_SOURCES))
SFILES		:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.s)))
BINFILES	:=	$(foreach dir,$(DATA),$(notdir $(wildcard $(dir)/*.*)))

#---------------------------------------------------------------------------------
# use CXX for linking C++ projects, CC for standard C
#---------------------------------------------------------------------------------
ifeq ($(strip $(CPPFILES)),)
#---------------------------------------------------------------------------------
	export LD	:=	$(CC)
#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------
	export LD	:=	$(CXX)
#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------

export OFILES_BIN	:=	$(addsuffix .o,$(BINFILES))
export OFILES_SRC	:=	$(CPPFILES:.cpp=.o) $(CFILES:.c=.o) $(SFILES:.s=.o)
export OFILES 		:=	$(OFILES_BIN) $(OFILES_SRC)
export HFILES_BIN	:=	$(addsuffix .h,$(subst .,_,$(BINFILES)))

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
			$(foreach dir,$(LIBDIRS),-I$(dir)/include) \
			$(foreach dir,$(LIBRARY_INCLUDES),-I$(dir)) \
			-I$(CURDIR)/$(BUILD)

export LIBPATHS	:=	$(foreach dir,$(LIBDIRS),-L$(dir)/lib)

.PHONY: $(BUILD) clean all qemu qemudbg

#---------------------------------------------------------------------------------
all: $(BUILD)

ifeq ($(PLATFORM), qemu)

export QEMU := qemu-system-aarch64
#export QEMU := ~/qemu/aarch64-softmmu/qemu-system-aarch64

QEMUFLAGS :=	-nographic -machine virt,virtualization=on,accel=tcg,gic-version=2 -cpu cortex-a57 -smp 4 -m 1024\
				-kernel thermosphere.elf -d unimp,guest_errors -semihosting-config enable,target=native\
				-chardev socket,id=uart,port=2222,host=0.0.0.0,server,nowait -chardev stdio,id=test -serial chardev:uart\
				-monitor tcp:localhost:3333,server,nowait

qemu: all
	@$(QEMU) $(QEMUFLAGS)

qemudbg: all
	@$(QEMU) $(QEMUFLAGS) -s -S

endif

$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

#---------------------------------------------------------------------------------
clean:
	@echo clean ...
	@rm -fr $(BUILD) $(TARGET).bin $(TARGET).elf


#---------------------------------------------------------------------------------
else
.PHONY:	all

DEPENDS	:=	$(OFILES:.o=.d)

#---------------------------------------------------------------------------------
# main targets
#---------------------------------------------------------------------------------
all	:	$(OUTPUT).bin

$(OUTPUT).bin	:	$(OUTPUT).elf
	$(OBJCOPY) -S -O binary $< $@
	@echo built ... $(notdir $@)

$(OUTPUT).elf	:	$(OFILES)

%.elf:
	@echo linking $(notdir $@)
	$(LD) $(LDFLAGS) $(OFILES) $(LIBPATHS) $(LIBS) -o $@
	@$(NM) -CSn $@ > $(notdir $*.lst)

$(OFILES_SRC)	: $(HFILES_BIN)

#---------------------------------------------------------------------------------
# you need a rule like this for each extension you use as binary data
#---------------------------------------------------------------------------------
%.bin.o	%_bin.h:	%.bin
#---------------------------------------------------------------------------------
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------------
