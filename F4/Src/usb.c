#include "stm32f4xx.h"
#include <string.h>
#include "common.h"
#include "config.h"
#include "usb.h"
#include "hid.h"

#define USB_OTG_FS_GLOBAL   ((USB_OTG_GlobalTypeDef *) USB_OTG_FS_PERIPH_BASE)
#define USB_OTG_FS_DEV      ((USB_OTG_DeviceTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_DEVICE_BASE))
#define USB_OTG_FS_INEP(i)  ((USB_OTG_INEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_IN_ENDPOINT_BASE + ((i) * USB_OTG_EP_REG_SIZE)))
#define USB_OTG_FS_OUTEP(i) ((USB_OTG_OUTEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_OUT_ENDPOINT_BASE + ((i) * USB_OTG_EP_REG_SIZE)))
#define USB_OTG_FS_FIFO(i)  ((__IO uint32_t *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_FIFO_BASE + ((i) * USB_OTG_FIFO_SIZE)))

static uint8_t setup_buffer[8];
static uint8_t rx_buffer[64];
static uint16_t rx_len = 0;
static volatile uint8_t pending_address = 0;
static volatile bool address_pending = false;

void USB_SetAddress(uint8_t address)
{
    /* Programmed in the EP0 IN completion handler (after the status stage) */
    pending_address = address & 0x7F;
    address_pending = true;
}

void USB_Shutdown(void)
{
    NVIC_DisableIRQ(OTG_FS_IRQn);
    if (RCC->AHB2ENR & RCC_AHB2ENR_OTGFSEN) {
        /* Soft Disconnect: disable D+ pull-up */
        USB_OTG_FS_DEV->DCTL |= USB_OTG_DCTL_SDIS;
        SLEEP_M(25);
        /* Power down PHY */
        USB_OTG_FS_GLOBAL->GCCFG &= ~USB_OTG_GCCFG_PWRDWN;
        /* Disable clock */
        RCC->AHB2ENR &= ~RCC_AHB2ENR_OTGFSEN;
    }
}

void USB_Init(void)
{
    /* Enable GPIOA and OTG_FS clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;

    /* Configure PA11 (DM) and PA12 (DP) as AF10 (OTG_FS) */
    GPIOA->MODER &= ~((3U << (11 * 2)) | (3U << (12 * 2)));
    GPIOA->MODER |= (2U << (11 * 2)) | (2U << (12 * 2)); /* Alternate Function */

    GPIOA->AFR[1] &= ~((0xFU << ((11 - 8) * 4)) | (0xFU << ((12 - 8) * 4)));
    GPIOA->AFR[1] |= (10U << ((11 - 8) * 4)) | (10U << ((12 - 8) * 4)); /* AF10 */

    GPIOA->OSPEEDR |= (3U << (11 * 2)) | (3U << (12 * 2)); /* Very High Speed */
    GPIOA->OTYPER &= ~((1U << 11) | (1U << 12));           /* Push-Pull */
    GPIOA->PUPDR &= ~((3U << (11 * 2)) | (3U << (12 * 2)));  /* No pull */

    /* Ensure soft-disconnect was asserted */
    USB_OTG_FS_DEV->DCTL |= USB_OTG_DCTL_SDIS;
    SLEEP_M(25);

    /* Power up internal Full-Speed transceiver, disable VBUS sensing */
    USB_OTG_FS_GLOBAL->GCCFG |= USB_OTG_GCCFG_PWRDWN;
    USB_OTG_FS_GLOBAL->GCCFG &= ~USB_OTG_GCCFG_VBUSBSEN;
    USB_OTG_FS_GLOBAL->GCCFG |= USB_OTG_GCCFG_NOVBUSSENS;

    /* Core soft reset */
    while (!(USB_OTG_FS_GLOBAL->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL));
    USB_OTG_FS_GLOBAL->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    uint32_t to = 100000;
    while ((USB_OTG_FS_GLOBAL->GRSTCTL & USB_OTG_GRSTCTL_CSRST) && --to);
    SLEEP_M(5);

    /* Force Device Mode */
    USB_OTG_FS_GLOBAL->GUSBCFG &= ~USB_OTG_GUSBCFG_FHMOD;
    USB_OTG_FS_GLOBAL->GUSBCFG |= USB_OTG_GUSBCFG_FDMOD;
    SLEEP_M(25);

    /* Configure Full-Speed device (internal PHY) */
    USB_OTG_FS_DEV->DCFG |= USB_OTG_DCFG_DSPD_0 | USB_OTG_DCFG_DSPD_1;

    /* Set FIFO sizes (total RAM 1280 bytes = 320 32-bit words) */
    USB_OTG_FS_GLOBAL->GRXFSIZ = 128;                          /* RX FIFO: 128 words (512B) */
    USB_OTG_FS_GLOBAL->DIEPTXF0_HNPTXFSIZ = (64 << 16) | 128;  /* EP0 TX: 64 words (256B) */
    USB_OTG_FS_GLOBAL->DIEPTXF[0] = (64 << 16) | (128 + 64);   /* EP1 TX: 64 words (256B) */

    /* Flush all FIFOs */
    USB_OTG_FS_GLOBAL->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (0x10 << 6) | USB_OTG_GRSTCTL_RXFFLSH;
    to = 100000;
    while ((USB_OTG_FS_GLOBAL->GRSTCTL & (USB_OTG_GRSTCTL_TXFFLSH | USB_OTG_GRSTCTL_RXFFLSH)) && --to);

    /* Clear pending interrupts */
    USB_OTG_FS_GLOBAL->GINTSTS = 0xFFFFFFFF;

    /* Unmask interrupts */
    USB_OTG_FS_GLOBAL->GINTMSK = USB_OTG_GINTMSK_USBRST |
                                 USB_OTG_GINTMSK_ENUMDNEM |
                                 USB_OTG_GINTMSK_RXFLVLM |
                                 USB_OTG_GINTMSK_IEPINT |
                                 USB_OTG_GINTMSK_OEPINT;

    USB_OTG_FS_GLOBAL->GAHBCFG |= USB_OTG_GAHBCFG_GINT; /* Global interrupt unmask */

    NVIC_EnableIRQ(OTG_FS_IRQn);

    /* Soft Connect: enable internal D+ pull-up */
    USB_OTG_FS_DEV->DCTL &= ~USB_OTG_DCTL_SDIS;
}

void USB_SendData(uint8_t ep, const uint8_t *data, uint16_t length)
{
    if (length == 0) {
        /* Zero Length Packet (ZLP) */
        USB_OTG_FS_INEP(ep)->DIEPTSIZ = (1U << 19) | 0U;
        USB_OTG_FS_INEP(ep)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;
        return;
    }

    USB_OTG_FS_INEP(ep)->DIEPTSIZ = (1U << 19) | length;
    USB_OTG_FS_INEP(ep)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;

    uint32_t words = (length + 3) / 4;
    const uint32_t *src = (const uint32_t *)data;
    for (uint32_t i = 0; i < words; i++) {
        *USB_OTG_FS_FIFO(ep) = src[i];
    }
}

void OTG_FS_IRQHandler(void)
{
    uint32_t gintsts = USB_OTG_FS_GLOBAL->GINTSTS;

    /* USB Reset interrupt */
    if (gintsts & USB_OTG_GINTSTS_USBRST) {
        USB_OTG_FS_GLOBAL->GINTSTS = USB_OTG_GINTSTS_USBRST;
        USB_OTG_FS_DEV->DCFG &= ~USB_OTG_DCFG_DAD;
        address_pending = false;
        pending_address = 0;

        /* Configure EP0 IN as control endpoint, 64-byte packets.
         * EPTYP=00 (control), MPSIZ=64, USBAEP=1, TXFNUM=0. */
        USB_OTG_FS_INEP(0)->DIEPCTL =
            USB_OTG_DIEPCTL_USBAEP | (64U & USB_OTG_DIEPCTL_MPSIZ);

        /* Configure EP0 OUT as control endpoint, 64-byte packets. */
        USB_OTG_FS_OUTEP(0)->DOEPCTL =
            USB_OTG_DOEPCTL_USBAEP | (64U & 0x7FFU);

        /* Arm EP0 OUT for one SETUP/OUT transaction (3 hc transfers) */
        USB_OTG_FS_OUTEP(0)->DOEPTSIZ = (3U << 29) | (1U << 19) | 64U;
        USB_OTG_FS_OUTEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;

        /* Unmask Endpoint interrupts */
        USB_OTG_FS_DEV->DAINTMSK = (1U << 0) | (1U << 1) | (1U << 16) | (1U << 17);
        USB_OTG_FS_DEV->DOEPMSK = USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM;
        USB_OTG_FS_DEV->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;
    }

    /* Enumeration Done */
    if (gintsts & USB_OTG_GINTSTS_ENUMDNE) {
        USB_OTG_FS_GLOBAL->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
        /* Full-Speed device: EP0 MPS = 64 bytes on both directions */
        USB_OTG_FS_INEP(0)->DIEPCTL =
            (USB_OTG_FS_INEP(0)->DIEPCTL & ~USB_OTG_DIEPCTL_MPSIZ) | 64U;
    }

    /* RX FIFO non-empty */
    if (gintsts & USB_OTG_GINTSTS_RXFLVL) {
        uint32_t rxstatus = USB_OTG_FS_GLOBAL->GRXSTSP;
        uint8_t ep = rxstatus & 0x0F;
        uint32_t bcnt = (rxstatus >> 4) & 0x7FF;
        uint8_t pktstatus = (rxstatus >> 17) & 0x0F;

        if (pktstatus == 0x06) {
            /* SETUP data packet received */
            uint32_t w0 = *USB_OTG_FS_FIFO(0);
            uint32_t w1 = *USB_OTG_FS_FIFO(0);
            setup_buffer[0] = (uint8_t)(w0);
            setup_buffer[1] = (uint8_t)(w0 >> 8);
            setup_buffer[2] = (uint8_t)(w0 >> 16);
            setup_buffer[3] = (uint8_t)(w0 >> 24);
            setup_buffer[4] = (uint8_t)(w1);
            setup_buffer[5] = (uint8_t)(w1 >> 8);
            setup_buffer[6] = (uint8_t)(w1 >> 16);
            setup_buffer[7] = (uint8_t)(w1 >> 24);
        }
        else if (pktstatus == 0x02) {
            /* OUT data packet received */
            uint32_t words = (bcnt + 3) / 4;
            for (uint32_t i = 0; i < words; i++) {
                uint32_t w = *USB_OTG_FS_FIFO(ep);
                for (uint32_t b = 0; b < 4; b++) {
                    if ((i * 4 + b) < bcnt && (i * 4 + b) < sizeof(rx_buffer)) {
                        rx_buffer[i * 4 + b] = (uint8_t)(w >> (b * 8));
                    }
                }
            }
            rx_len = (bcnt < sizeof(rx_buffer)) ? (uint16_t)bcnt : (uint16_t)sizeof(rx_buffer);
        }
        else if (pktstatus == 0x04) {
            /* SETUP completed.
             * Dispatch the request BEFORE popping the data (already done
             * above via 0x06) and re-arm EP0 OUT with a fresh transfer. */
            HIDUSB_SetupHandler((const USB_SetupPacket *)setup_buffer);
            USB_OTG_FS_OUTEP(0)->DOEPTSIZ = (3U << 29) | (1U << 19) | 64U;
            USB_OTG_FS_OUTEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
        }
        else if (pktstatus == 0x03) {
            /* OUT transfer completed */
            if (ep == 0 && rx_len > 0) {
                HIDUSB_HandleData(rx_buffer, rx_len);
                rx_len = 0;
            } else if (ep == 0) {
                /* Empty OUT status stage: nothing to process */
            }
            /* Re-arm EP0 OUT */
            USB_OTG_FS_OUTEP(0)->DOEPTSIZ = (3U << 29) | (1U << 19) | 64U;
            USB_OTG_FS_OUTEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
        }
    }

    /* IN Endpoint interrupt */
    if (gintsts & USB_OTG_GINTSTS_IEPINT) {
        uint32_t daint = USB_OTG_FS_DEV->DAINT;
        if (daint & (1U << 0)) {
            USB_OTG_FS_INEP(0)->DIEPINT = USB_OTG_FS_INEP(0)->DIEPINT;
            if (address_pending) {
                USB_OTG_FS_DEV->DCFG = (USB_OTG_FS_DEV->DCFG & ~USB_OTG_DCFG_DAD) |
                                       ((uint32_t)pending_address << USB_OTG_DCFG_DAD_Pos);
                pending_address = 0;
                address_pending = false;
            }
        }
        if (daint & (1U << 1)) {
            USB_OTG_FS_INEP(1)->DIEPINT = USB_OTG_FS_INEP(1)->DIEPINT;
        }
    }

    /* OUT Endpoint interrupt */
    if (gintsts & USB_OTG_GINTSTS_OEPINT) {
        uint32_t daint = USB_OTG_FS_DEV->DAINT;
        if (daint & (1U << 16)) {
            USB_OTG_FS_OUTEP(0)->DOEPINT = USB_OTG_FS_OUTEP(0)->DOEPINT;
        }
        if (daint & (1U << 17)) {
            USB_OTG_FS_OUTEP(1)->DOEPINT = USB_OTG_FS_OUTEP(1)->DOEPINT;
        }
    }
}
