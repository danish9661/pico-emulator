#ifndef USBDEV_H
#define USBDEV_H
#include <stdint.h>

/* Generic USB host engine (emulator-as-host). usb.c keeps the
 * enumeration/control state machine; this module owns the endpoint
 * registry parsed from the guest config descriptor and class pumps:
 *  - CDC data endpoints mirror into usb.c's stdio bridge
 *  - HID interrupt IN: scripted boot-keyboard reports (-usb-keys)
 *  - MSC bulk, two mutually exclusive personalities (-usb-msc):
 *    * guest-as-host (-usb-msc <file>): the guest firmware runs a USB
 *      host MSC driver and SENDS CBWs; the emulator is the storage
 *      device, serving sectors from / writing sectors to <file>
 *      (usbhost_ep_out receives CBWs+WRITE data, usbhost_ep_in
 *      returns READ data then CSW).
 *    * guest-as-device (-usb-msc-host[-write] <file>): the guest
 *      firmware is a USB MSC *device* (e.g. CircuitPython's CIRCUITPY
 *      drive). The emulator is the storage HOST and INITIATES Bulk-
 *      Only Transport itself: it fills the guest's bulk OUT endpoint
 *      with CBWs (and WRITE data) and harvests bulk-IN data/CSWs via
 *      usbhost_msc_devhost_out_fill / _in_pickup (called from the
 *      usb.c pump, which owns DPRAM buffer completion). Sector data
 *      comes from / goes to <file> verbatim -- this is faithful BOT
 *      transport only, not a FAT implementation.
 *  - other classes: opaque loopback queues */
void usbhost_parse_config(const uint8_t *buf, int len);
int  usbhost_ep_count_get(void);
int  usbhost_ep(int idx, int *epnum, int *is_in, int *xfer, int *cls);
int  usbhost_has_class(int cls);
/* Returns 1 if post-config class setup handled (HID/MSC), 0 = CDC flow. */
int  usbhost_post_config_setup(void);
int  usbhost_hid_class_request(uint8_t bmReq, uint8_t bReq, uint16_t wVal,
                               uint16_t wIdx, uint16_t wLen, uint8_t *data);
int  usbhost_ep_out_pending(int epnum, int iface_class);
int  usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap);
int  usbhost_ep_out(int epnum, int iface_class, const uint8_t *buf, int len);
void usbhost_set_keys(const char *text);
int  usbhost_keys_enabled(void);
/* Guest-as-host virtual boot-keyboard device (for TinyUSB-host guests
 * driven by -usb-keys): usb.c's EP0 responder feeds raw SETUP packets
 * here; this module owns the descriptors and request semantics.
 * Returns the transfer stage the responder should run:
 *   0 = STATUS_IN only, 1 = DATA_IN (*len_out bytes in data[]),
 *   2 = DATA_OUT (consume one OUT packet, then STATUS_IN). */
int  usbhost_guesthost_setup(const uint8_t setup[8], uint8_t *data, int *len_out);
int  usbhost_guesthost_active(void); /* SET_CONFIGURATION received */
int  usbhost_open_msc(const char *path);
void usbhost_msc_reset(void);

/* Guest-as-device MSC host initiation (emulator-as-host BOT client).
 * write==0: INQUIRY/TUR/READ CAPACITY, then READ(10) the whole guest
 * volume into the image file (created/truncated, sized from the
 * device's READ CAPACITY). write==1: same preamble, then WRITE(10)
 * every image block to the guest, SYNCHRONIZE CACHE, then READ(10)
 * the written blocks back into the image (round-trip evidence). */
int  usbhost_open_msc_devhost(const char *path, int write_mode);
int  usbhost_msc_devhost_active(void);
int  usbhost_msc_devhost_done(void);
/* Fill a guest bulk-OUT DPRAM buffer with the next host packet
 * (CBW 31B, or a WRITE(10) data chunk). Returns bytes placed
 * (>=0; 0 = zero-length packet), or -1 to NAK (nothing to send now:
 * waiting for a data/CSW packet, finished, or wrong endpoint). */
int  usbhost_msc_devhost_out_fill(int epnum, uint8_t *buf, int cap);
/* Harvest one guest bulk-IN packet (data chunk or CSW) from a DPRAM
 * buffer. Returns bytes consumed, or -1 if not devhost/wrong ep.
 * The usb.c pump completes the IN buffer (clear AVAIL|FULL, LEN
 * preserved) whenever this returns >= 0. */
int  usbhost_msc_devhost_in_pickup(int epnum, const uint8_t *buf, int len);

#endif
