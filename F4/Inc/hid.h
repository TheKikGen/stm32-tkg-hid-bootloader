#ifndef HID_H_
#define HID_H_

#include <stdint.h>
#include <stdbool.h>
#include "common.h"
#include "usb.h"

extern volatile BootloaderState_t BootloaderState;

void HIDUSB_SetupHandler(const USB_SetupPacket *setup);
void HIDUSB_HandleData(const uint8_t *data, uint32_t length);

#endif /* HID_H_ */
