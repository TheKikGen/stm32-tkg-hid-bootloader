#ifndef USB_H_
#define USB_H_

#include <stdint.h>
#include <stdbool.h>

#define MAX_EP_NUM 2
#define MAX_BUFFER_SIZE 64

typedef struct {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} __attribute__((packed)) USB_SetupPacket;

/* USB Standard Request Codes */
#define USB_REQUEST_GET_STATUS          0x00
#define USB_REQUEST_CLEAR_FEATURE       0x01
#define USB_REQUEST_SET_FEATURE         0x03
#define USB_REQUEST_SET_ADDRESS         0x05
#define USB_REQUEST_GET_DESCRIPTOR      0x06
#define USB_REQUEST_SET_DESCRIPTOR      0x07
#define USB_REQUEST_GET_CONFIGURATION   0x08
#define USB_REQUEST_SET_CONFIGURATION   0x09
#define USB_REQUEST_GET_INTERFACE       0x0A
#define USB_REQUEST_SET_INTERFACE       0x0B
#define USB_REQUEST_SYNC_FRAME          0x0C

/* HID Class Request Codes */
#define HID_REQUEST_GET_REPORT          0x01
#define HID_REQUEST_GET_IDLE            0x02
#define HID_REQUEST_GET_PROTOCOL        0x03
#define HID_REQUEST_SET_REPORT          0x09
#define HID_REQUEST_SET_IDLE            0x0A
#define HID_REQUEST_SET_PROTOCOL        0x0B

/* USB Descriptor Types */
#define USB_DEVICE_DESC_TYPE            0x01
#define USB_CFG_DESC_TYPE               0x02
#define USB_STR_DESC_TYPE               0x03
#define USB_IFACE_DESC_TYPE             0x04
#define USB_EP_DESC_TYPE                0x05
#define USB_HID_DESC_TYPE               0x21
#define USB_REPORT_DESC_TYPE            0x22

void USB_Init(void);
void USB_Shutdown(void);
void USB_SendData(uint8_t ep, const uint8_t *data, uint16_t length);
void OTG_FS_IRQHandler(void);

/* Set a new USB device address. It must be applied after the status stage
 * (EP0 IN ZLP) completes, so the request handler only records it here. */
void USB_SetAddress(uint8_t address);

#endif /* USB_H_ */
