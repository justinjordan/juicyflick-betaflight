# WASM: the simulator platform compiled with Emscripten for web browsers.
# Build with: make TARGET=WASM   (emcc must be on the PATH, see emsdk_env.sh)

PLATFORM_SDK := none

# Same feature set as SITL (common_pre.h keys DShot etc. off -DSITL)
TARGET_FLAGS += -DSITL

# Parameter group sections the WebAssembly linker can bound (see the header)
TARGET_FLAGS += -include $(TARGET_PLATFORM_DIR)/wasm/wasm_sections.h

# Motor-noise filters and simulated DShot ESCs (see the header)
TARGET_FLAGS += -include $(TARGET_PLATFORM_DIR)/wasm/wasm_features.h

DEFAULT_OUTPUT := exe

INCLUDE_DIRS := \
        $(INCLUDE_DIRS) \
        $(TARGET_PLATFORM_DIR) \
        $(TARGET_PLATFORM_DIR)/include \
        $(LIB_MAIN_DIR)/dyad

MCU_COMMON_SRC  := \
        SIMULATOR/wasm/wasm_platform.c \
        SIMULATOR/wasm/serial_wasm.c \
        SIMULATOR/wasm/dshot_wasm.c

ARCH_FLAGS      =
DEVICE_FLAGS    =
LD_SCRIPT       =
STARTUP_SRC     =

MCU_FLASH_SIZE  := 2048

ARM_SDK_PREFIX  =

# Emscripten replaces the host compiler and binutils
CROSS_CC        := emcc
CROSS_CXX       := em++
OBJCOPY         := true
SIZE            := true

MCU_EXCLUDES = \
        drivers/rx/rx_xn297.c \
        drivers/display_ug2864hsweg01.c \
        telemetry/crsf.c \
        telemetry/ghst.c \
        telemetry/srxl.c \
        io/displayport_oled.c

TARGET_MAP  = $(OBJECT_DIR)/$(FORKNAME)_$(TARGET).map

OPTIMISE_DEFAULT    := -O3
OPTIMISE_SPEED      := -O3
OPTIMISE_SIZE       := -Os
LTO_FLAGS           := $(OPTIMISATION_BASE) $(OPTIMISE_SPEED)

# clang: no GCC linker plugin; warnings that GCC-only flags trigger are not errors
CFLAGS_DISABLED := -Werror -Wunsafe-loop-optimizations -fuse-linker-plugin

# Functions the page calls (see wasm_platform.c and serial_wasm.c)
# (one line: a backslash continuation would put spaces into the list)
WASM_EXPORTS := _bf_init,_bf_run_until_us,_bf_time_us,_bf_set_imu,_bf_set_baro,_bf_set_battery,_bf_rc_buffer,_bf_rc_commit,_bf_motor_buffer,_bf_motor_count,_bf_esc_erpm_buffer,_bf_is_armed,_bf_arming_disable_flags,_bf_arming_disable_flag_name,_bf_sound_events,_bf_sound_event_count,_bf_eeprom_ptr,_bf_eeprom_size,_bf_uart_buffer,_bf_uart_rx,_bf_uart_tx,_bf_uart_count,_malloc,_free

LD_FLAGS    := \
            $(LTO_FLAGS) \
            $(DEBUG_FLAGS) \
            -lm \
            -sMODULARIZE=1 \
            -sEXPORT_ES6=1 \
            -sEXPORT_NAME=createBetaflight \
            -sINVOKE_RUN=0 \
            -sENVIRONMENT=web,worker,node \
            -sALLOW_MEMORY_GROWTH=1 \
            -sSTACK_SIZE=1048576 \
            -sEXPORTED_FUNCTIONS=$(WASM_EXPORTS) \
            -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAPU16,HEAPF32,UTF8ToString
