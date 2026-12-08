TARGET_MCU        := SIMULATOR
TARGET_MCU_FAMILY := WASM
SIMULATOR_BUILD    = yes

TARGET_SRC = \
            drivers/accgyro/accgyro_virtual.c \
            drivers/barometer/barometer_virtual.c \
            drivers/compass/compass_virtual.c \
            io/gps_virtual.c \
            blackbox/blackbox_virtual.c
