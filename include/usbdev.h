#ifndef USBDEV_H
#define USBDEV_H
#include <stdint.h>

/* Generic USB host engine (emulator-as-host). usb.c keeps the
 * enumeration/control state machine; this module owns the endpoint
 * registry parsed from the guest config descriptor and class pumps:
 *  - CDC data endpoints mirror into usb.c's stdio bridge
 *  - HID interrupt IN: scripted boot-keyboard reports (-usb-keys)
 *  - MSC bulk: Bulk-Only Transport vs host file (-usb-msc <file>)
 *  - other classes: opaque loopback queues */
void usbhost_parse_config(const uint8_t *buf, int len);
int  usbhost_ep_count_get(void);
int  usbhost_ep(int idx, int *epnum, int *is_in, int *xfer, int *cls);
int  usbhost_has_class(int cls);
/* Returns 1 if post-config class setup handled (HID/MSC), 0 = CDC flow. */
int  usbhost_post_config_setup(void);
int  usbhost_hid_class_request(uint8_t bmReq, uint8_t bReq, uint16_t wVal,
                               uint16_t wIdx, uint16_t wLen, uint8_t *data);
int  usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap);
int  usbhost_ep_out(int epnum, int iface_class, const uint8_t *buf, int len);
void usbhost_set_keys(const char *text);
int  usbhost_open_msc(const char *path);

#endif
