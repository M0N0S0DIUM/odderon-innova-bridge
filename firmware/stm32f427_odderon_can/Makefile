CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

CFLAGS  := -mcpu=cortex-m4 -mthumb -Os -ffreestanding -nostdlib -Wall -Wextra
LDFLAGS := -T linker_app.ld -lgcc

TARGET  := odderon_5310_can_app
SRCS    := main.c usb_cdc.c lcd.c esp32.c blackbox.c

.PHONY: all flash clean

all: $(TARGET).bin

$(TARGET).elf: $(SRCS) usb_cdc.h lcd.h esp32.h blackbox.h linker_app.ld
	$(CC) $(CFLAGS) $(SRCS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

flash: $(TARGET).bin
	python3 ../../tools/usb_boot_flash.py $(TARGET).bin

clean:
	rm -f $(TARGET).elf $(TARGET).bin
