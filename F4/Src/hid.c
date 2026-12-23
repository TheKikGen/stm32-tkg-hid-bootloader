#include "stm32f4xx.h"
#include <string.h>
#include <stdbool.h>
#include "common.h"
#include "config.h"
#include "flash.h"
#include "usb.h"
#include "hid.h"

#define VID_L 0x09
#define VID_H 0x12 /* 0x1209 */
#define PID_L 0xBA
#define PID_H 0xBE /* 0xBEBA */

volatile BootloaderState_t BootloaderState = BTL_WAITING;

static const uint8_t CMD_SIGN[8] = {'B', 'T', 'L', 'D', 'C', 'M', 'D', 2};

/* Flash accumulation buffer: 1024 bytes */
static uint8_t BlockBuffer[1024];
static uint16_t BlockBytes = 0;
static uint32_t CurrentBlock = 0;
static uint8_t cksum = 0;
static bool simul = false;

static const uint16_t DeviceStatus = 0x0000;
static uint16_t DeviceConfigured = 0;

/* USB Descriptors */
static const uint8_t USB_DeviceDescriptor[] = {
    0x12,                   /* bLength */
    0x01,                   /* bDescriptorType (Device) */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0x00,                   /* bDeviceClass */
    0x00,                   /* bDeviceSubClass */
    0x00,                   /* bDeviceProtocol */
    64,                     /* bMaxPacketSize0 = 64 */
    VID_L, VID_H,           /* idVendor */
    PID_L, PID_H,           /* idProduct */
    VERSION_MINOR, VERSION_MAJOR, /* bcdDevice (common.h version) */
    0x01,                   /* iManufacturer */
    0x02,                   /* iProduct */
    0x00,                   /* iSerialNumber */
    0x01                    /* bNumConfigurations */
};

static const uint8_t USB_ReportDescriptor[32] = {
    0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,             /* Usage (0x01) */
    0xA1, 0x01,             /* Collection (Application) */
    0x09, 0x02,             /*   Usage (0x02) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x25, 0xFF,             /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, 0x08,             /*   Report Count (8) */
    0x81, 0x02,             /*   Input (Data,Var,Abs) */
    0x09, 0x03,             /*   Usage (0x03) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x25, 0xFF,             /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, 0x40,             /*   Report Count (64) */
    0x91, 0x02,             /*   Output (Data,Var,Abs) */
    0xC0                    /* End Collection */
};

static const uint8_t USB_ConfigurationDescriptor[] = {
    0x09,                   /* bLength */
    0x02,                   /* bDescriptorType (Configuration) */
    0x22, 0x00,             /* wTotalLength (34) */
    0x01,                   /* bNumInterfaces (1) */
    0x01,                   /* bConfigurationValue */
    0x00,                   /* iConfiguration */
    0xC0,                   /* bmAttributes (Self-Powered) */
    0x32,                   /* bMaxPower (100mA) */

    /* Interface Descriptor */
    0x09,                   /* bLength */
    0x04,                   /* bDescriptorType (Interface) */
    0x00,                   /* bInterfaceNumber */
    0x00,                   /* bAlternateSetting */
    0x01,                   /* bNumEndpoints (1: EP1 IN) */
    0x03,                   /* bInterfaceClass (HID) */
    0x00,                   /* bInterfaceSubClass */
    0x00,                   /* bInterfaceProtocol */
    0x00,                   /* iInterface */

    /* HID Descriptor */
    0x09,                   /* bLength */
    0x21,                   /* bDescriptorType (HID) */
    0x11, 0x01,             /* bcdHID (1.11) */
    0x00,                   /* bCountryCode */
    0x01,                   /* bNumDescriptors */
    0x22,                   /* bDescriptorType[0] (HID Report) */
    sizeof(USB_ReportDescriptor), 0x00,

    /* Endpoint 1 IN Descriptor */
    0x07,                   /* bLength */
    0x05,                   /* bDescriptorType (Endpoint) */
    0x81,                   /* bEndpointAddress (EP1 IN) */
    0x03,                   /* bmAttributes (Interrupt) */
    0x08, 0x00,             /* wMaxPacketSize (8) */
    0x05                    /* bInterval (5ms) */
};

static const uint8_t USB_LangIDStringDescriptor[] = {
    0x04, 0x03, 0x09, 0x04
};

static const uint8_t USB_ProductStringDescriptor[] = {
    18, 0x03,
    'T', 0, 'K', 0, 'G', 0, 'L', 0, ' ', 0, 'B', 0, 'T', 0, 'L', 0
};

static void HIDUSB_GetDescriptor(const USB_SetupPacket *setup)
{
    const uint8_t *desc = NULL;
    uint16_t len = 0;

    switch (setup->wValue >> 8) {
    case USB_DEVICE_DESC_TYPE:
        desc = USB_DeviceDescriptor;
        len = sizeof(USB_DeviceDescriptor);
        break;

    case USB_CFG_DESC_TYPE:
        desc = USB_ConfigurationDescriptor;
        len = sizeof(USB_ConfigurationDescriptor);
        break;

    case USB_REPORT_DESC_TYPE:
        desc = USB_ReportDescriptor;
        len = sizeof(USB_ReportDescriptor);
        break;

    case USB_STR_DESC_TYPE:
        switch (setup->wValue & 0xFF) {
        case 0:
            desc = USB_LangIDStringDescriptor;
            len = sizeof(USB_LangIDStringDescriptor);
            break;
        case 1:
        case 2:
            desc = USB_ProductStringDescriptor;
            len = sizeof(USB_ProductStringDescriptor);
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }

    if (desc) {
        if (len > setup->wLength) len = setup->wLength;
        USB_SendData(0, desc, len);
    } else {
        USB_SendData(0, NULL, 0);
    }
}

#define USB_OTG_FS_INEP_LOCAL(i) ((USB_OTG_INEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_IN_ENDPOINT_BASE + ((i) * USB_OTG_EP_REG_SIZE)))
#define USB_OTG_FS_OUTEP_LOCAL(i) ((USB_OTG_OUTEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_OUT_ENDPOINT_BASE + ((i) * USB_OTG_EP_REG_SIZE)))

void HIDUSB_SetupHandler(const USB_SetupPacket *setup)
{
    /* Handle HID Class Requests */
    if ((setup->bmRequestType & 0x60) == 0x20) {
        if (setup->bRequest == HID_REQUEST_SET_REPORT) {
            /* Prepare EP0 OUT to receive the report data (64 bytes) and
             * arm it for one transfer (3 hc transfers as for SETUP). */
            USB_OTG_FS_OUTEP_LOCAL(0)->DOEPTSIZ = (3U << 29) | (1U << 19) | 64U;
            USB_OTG_FS_OUTEP_LOCAL(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
            return;
        }
        /* SET_IDLE (0x0A), SET_PROTOCOL (0x0B), etc. -> ACK with ZLP */
        USB_SendData(0, NULL, 0);
        return;
    }

    /* Handle Standard USB Requests */
    switch (setup->bRequest) {
    case USB_REQUEST_SET_ADDRESS:
        /* Record the address and send the ZLP status stage; the actual
         * DCFG.DAD update is done by the OTG ISR when EP0 IN completes. */
        USB_SetAddress((uint8_t)setup->wValue);
        USB_SendData(0, NULL, 0); /* ZLP handshake */
        break;

    case USB_REQUEST_GET_DESCRIPTOR:
        HIDUSB_GetDescriptor(setup);
        break;

    case USB_REQUEST_GET_STATUS:
        USB_SendData(0, (const uint8_t *)&DeviceStatus, 2);
        break;

    case USB_REQUEST_CLEAR_FEATURE:
        USB_SendData(0, NULL, 0);
        break;

    case USB_REQUEST_GET_CONFIGURATION:
        USB_SendData(0, (const uint8_t *)&DeviceConfigured, 1);
        break;

    case USB_REQUEST_SET_CONFIGURATION:
        DeviceConfigured = 1;
        /* Configure EP1 IN Interrupt endpoint in OTG_FS: TX FIFO 1, Interrupt, Active, MPS=8 */
        USB_OTG_FS_INEP_LOCAL(1)->DIEPCTL = (1U << 22) | (3U << 18) | (1U << 15) | 8U;
        USB_SendData(0, NULL, 0); /* ZLP handshake */
        break;

    case USB_REQUEST_GET_INTERFACE:
    case USB_REQUEST_SET_INTERFACE:
        USB_SendData(0, NULL, 0);
        break;

    default:
        USB_SendData(0, NULL, 0);
        break;
    }
}

static BTLCommand_t HIDUSB_CheckCommand(const uint8_t *data)
{
    for (uint8_t i = 0; i < 7; i++) {
        if (data[i] != CMD_SIGN[i]) return CMD_NOT_A_CMD;
    }
    return (BTLCommand_t)data[7];
}

void HIDUSB_HandleData(const uint8_t *data, uint32_t length)
{
    LED1_ON;

    BTLCommand_t cmd = HIDUSB_CheckCommand(data);

    if (cmd == CMD_INFO) {
        uint8_t infoData[8];
        memset(infoData, 0, sizeof(infoData));
        uint16_t flashKb = *FLASH_SIZE_REG;
        if (flashKb == 0 || flashKb > 4096) flashKb = 512; /* Default safe fallback */
        infoData[0] = (uint8_t)(flashKb & 0xFF);
        infoData[1] = (uint8_t)(flashKb >> 8);
        /* PageOffset is expressed in 1 KB units, as expected by CLI/Web:
         * 16 * 1KB = 16KB = Sector 0 size -> USER_ADDR 0x08004000 */
        infoData[2] = (uint8_t)(USER_ADDR / 1024U);
        /* Bootloader version (bcdDevice) in bytes [3-4], little endian */
        infoData[3] = (uint8_t)VERSION_MINOR;
        infoData[4] = (uint8_t)VERSION_MAJOR;
        infoData[7] = CMD_INFO;
        USB_SendData(1, infoData, 8);
        return;
    }

    if (cmd == CMD_START) {
        CurrentBlock = 0;
        BlockBytes = 0;
        cksum = 0;
        BootloaderState = BTL_STARTED;

        uint8_t ackData[8];
        memset(ackData, 0, sizeof(ackData));
        ackData[7] = CMD_ACK;
        USB_SendData(1, ackData, 8);
        return;
    }

    if (cmd == CMD_END) {
        /* Flush a pending partial block (zero padded to 1024) so that a
         * firmware whose size is not a multiple of 1024 is written. */
        if (BlockBytes > 0) {
            memset(BlockBuffer + BlockBytes, 0, 1024 - BlockBytes);
            if (!simul) {
                FLASH_WriteBlock(USER_ADDR + (CurrentBlock * 1024), BlockBuffer, 1024);
            }
            for (uint32_t i = 0; i < 1024; i++) {
                cksum ^= BlockBuffer[i];
            }
            CurrentBlock++;
            BlockBytes = 0;
        }

        uint8_t endAck[8];
        memset(endAck, 0, sizeof(endAck));
        endAck[0] = cksum;
        endAck[7] = CMD_END;
        USB_SendData(1, endAck, 8);
        /* No blocking delay in the ISR: the main loop waits for the last
         * transfer, shuts USB down and reboots. */
        BootloaderState = BTL_END;
        return;
    }

    if (cmd == CMD_SIMUL) {
        simul = true;
        uint8_t ackData[8];
        memset(ackData, 0, sizeof(ackData));
        ackData[7] = CMD_ACK;
        USB_SendData(1, ackData, 8);
        return;
    }

    if (cmd == CMD_PAGE_OFFSET) {
        /* F4 application base is fixed to Sector 1; accept the command for
         * protocol compatibility (ACK) but ignore the offset. */
        uint8_t ackData[8];
        memset(ackData, 0, sizeof(ackData));
        ackData[7] = CMD_ACK;
        USB_SendData(1, ackData, 8);
        return;
    }

    /* Flashing payload data */
    if (BootloaderState >= BTL_STARTED) {
        uint32_t copyLen = length;
        if (BlockBytes + copyLen > 1024) copyLen = 1024 - BlockBytes;
        memcpy(BlockBuffer + BlockBytes, data, copyLen);
        BlockBytes += copyLen;

        if (BlockBytes >= 1024) {
            if (!simul) {
                uint32_t targetAddr = USER_ADDR + (CurrentBlock * 1024);
                FLASH_WriteBlock(targetAddr, BlockBuffer, 1024);
            }

            for (uint32_t i = 0; i < 1024; i++) {
                cksum ^= BlockBuffer[i];
            }

            CurrentBlock++;
            BlockBytes = 0;

            uint8_t ackData[8];
            memset(ackData, 0, sizeof(ackData));
            ackData[7] = CMD_ACK;
            USB_SendData(1, ackData, 8);
        }
    }
}
