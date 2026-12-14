CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size
PYTHON  ?= python3

CFLAGS  := -mcpu=cortex-m4 -mthumb -Oz -flto -fmerge-all-constants -ffunction-sections -fdata-sections -ffreestanding -nostdlib -Wall -Wextra
LDFLAGS := -T linker_app.ld -Wl,--gc-sections,-Map,odderon_5310_can_app.map -lgcc

TARGET  := odderon_5310_can_app
SRCS    := main.c usb_cdc.c lcd.c esp32.c blackbox.c diagnostic_rx.c
PROFILE ?= ../../src/odderon_innova_bridge/rhonda_2024.json
CONTRACT := diagnostic_contract.generated.h

.PHONY: all flash clean FORCE

all: $(TARGET).bin

$(CONTRACT): FORCE
	$(PYTHON) ../../tools/generate_diagnostic_contract.py --profile "$(PROFILE)" --output "$@.tmp"
	cmp -s "$@.tmp" "$@" || mv "$@.tmp" "$@"
	rm -f "$@.tmp"

$(TARGET).elf: $(SRCS) usb_cdc.h lcd.h esp32.h blackbox.h diagnostic_rx.h $(CONTRACT) linker_app.ld
	$(CC) -I. $(CFLAGS) $(SRCS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@.tmp
	$(PYTHON) -c 'import sys; from pathlib import Path; sys.path.insert(0, "../../tools"); from usb_boot_flash import validate_app_image; validate_app_image(Path(sys.argv[1]).read_bytes())' "$@.tmp"
	mv "$@.tmp" "$@"

flash: $(TARGET).bin
	$(PYTHON) ../../tools/usb_boot_flash.py $(TARGET).bin

clean:
	rm -f $(TARGET).elf $(TARGET).bin $(TARGET).bin.tmp $(TARGET).map $(CONTRACT)
