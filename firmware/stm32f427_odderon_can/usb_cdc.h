#ifndef ODDERON_USB_CDC_H
#define ODDERON_USB_CDC_H

typedef unsigned char  uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int   uint32_t;

void usb_cdc_init(void);
void usb_cdc_poll(void);
int  usb_cdc_is_configured(void);
uint32_t usb_cdc_link_epoch(void);
int  usb_cdc_read_byte(uint8_t *out);
void usb_cdc_write(const uint8_t *data, uint32_t len);
void usb_cdc_puts(const char *s);
void usb_cdc_flush(void);

#endif
