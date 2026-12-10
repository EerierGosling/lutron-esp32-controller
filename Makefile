# Build and flash with arduino-cli.
#   make setup      one time: install the ESP32 board package (Espressif's esp32:esp32 core)
#   make            compile
#   make flash      compile, then upload
#   make monitor    serial console at 115200 (Ctrl-C to quit)
#   make backup     save the board's whole flash to backups/<date>.bin
#   make restore BACKUP=backups/<date>.bin   write a backup back to the board
#   make flash PORT=/dev/cu.usbserial-XXXX   pick the port yourself (works for any target)
#
# The board is a classic ESP32 dev board (CP2102 USB-serial chip), not an ESP32-S3.

FQBN  ?= esp32:esp32:esp32
PORT  ?= $(firstword $(wildcard /dev/cu.usbserial*) $(wildcard /dev/cu.SLAB_USBtoUART*))
BAUD  ?= 115200
BUILD := build
# arduino-cli wants the folder named like the .ino, and this repo's folder is lutron-esp32
# (dash), so build from a copy in a folder with the right name.
SKETCH := $(BUILD)/lutron_esp32
SOURCES := lutron_esp32.ino cca_codec.c wifi_secrets.h
# The web pages and image are compiled in with #embed; this is where the compiler finds them.
EMBED := --build-property "compiler.cpp.extra_flags=--embed-dir=$(CURDIR)/web"
ESP32_INDEX := https://espressif.github.io/arduino-esp32/package_esp32_index.json

# esptool ships with the esp32 core; use the newest one installed.
ESPTOOL ?= $(lastword $(sort $(wildcard $(HOME)/Library/Arduino15/packages/esp32/tools/esptool_py/*/esptool)))
BACKUP_BAUD ?= 921600

.PHONY: all setup compile flash upload monitor backup restore clean port esptool

all: compile

setup:
	arduino-cli core update-index --additional-urls $(ESP32_INDEX)
	arduino-cli core install esp32:esp32 --additional-urls $(ESP32_INDEX)

compile: wifi_secrets.h
	@test -f lutron-flipper/cca_codec.h || { echo "lutron-flipper is empty: git submodule update --init"; exit 1; }
	rm -rf $(SKETCH) && mkdir -p $(SKETCH)
	rsync -a --delete lutron-flipper $(SOURCES) $(SKETCH)/
	arduino-cli compile --fqbn $(FQBN) $(EMBED) --build-path $(BUILD)/out $(SKETCH)

flash upload: compile port
	arduino-cli upload --fqbn $(FQBN) --input-dir $(BUILD)/out -p $(PORT) $(SKETCH)

monitor: port
	arduino-cli monitor -p $(PORT) -c baudrate=$(BAUD)

# Reads the flash size from the chip, then dumps all of it (bootloader, partitions, app, NVS).
backup: port esptool
	@mkdir -p backups
	@size=$$($(ESPTOOL) -p $(PORT) flash_id | sed -n 's/.*Detected flash size: \([0-9]*\)MB.*/\1/p'); \
	test -n "$$size" || { echo "couldn't read the flash size (hold BOOT while it connects?)"; exit 1; }; \
	out=backups/$$(date +%Y%m%d-%H%M%S).bin; \
	echo "backing up $${size}MB to $$out"; \
	$(ESPTOOL) -p $(PORT) -b $(BACKUP_BAUD) read_flash 0 $$(($$size * 1024 * 1024)) $$out && \
	echo "saved $$out"

restore: port esptool
	@test -n "$(BACKUP)" || { echo "pass BACKUP=backups/<file>.bin"; ls backups/*.bin 2>/dev/null; exit 1; }
	@test -f "$(BACKUP)" || { echo "$(BACKUP) not found"; exit 1; }
	$(ESPTOOL) -p $(PORT) -b $(BACKUP_BAUD) write_flash 0 $(BACKUP)

port:
	@test -n "$(PORT)" || { echo "no board found on /dev/cu.usbserial*; pass PORT=..."; exit 1; }

esptool:
	@test -x "$(ESPTOOL)" || { echo "esptool not found; run make setup"; exit 1; }

wifi_secrets.h:
	@echo "wifi_secrets.h is missing: copy wifi_secrets.h.example and fill in WIFI_SSID / WIFI_PASSWORD"; exit 1

clean:
	rm -rf $(BUILD)
