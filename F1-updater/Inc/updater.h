#ifndef UPDATER_H_
#define UPDATER_H_

#include <stdint.h>
#include <stdbool.h>

/* Application base: just after the 4 KB TKG bootloader */
#define APP_BASE_ADDR       (0x08000000UL + 0x1000UL)

/* Bootloader target address and size slots (4 KB = 2 HD pages) */
#define BTL_ADDR            (0x08000000UL)
#define BTL_MAX_SIZE        (0x1000UL)

/* Magic word understood by the TKG bootloader in BKP->DR10 / RTC->BKP0R */
#define MAGIC_WORD1         0x424C

/* Flash page size used by the updater:
 *  - Medium density (64/128 KB): 1024 bytes
 *  - High density (256 KB+):     2048 bytes
 * Detected at runtime from the MCU flash size register. */
#define MCU_REPORT_FLASH_MEMORY *((uint16_t *)0x1FFFF7E0)
#define IS_HIGH_DENSITY         (MCU_REPORT_FLASH_MEMORY > 128)

void delay_ms(uint32_t ms);
void delay_us(uint32_t us);

/* Flash programming helpers (return 0 on success) */
int  flash_erase_page(uint32_t addr, uint32_t page_size);
int  flash_program_page(uint32_t addr, const uint8_t *data, uint32_t len);
uint32_t flash_crc32(const uint8_t *data, uint32_t len);

/* Bootloader image embedded in the updater (generated .inc) */
extern const uint8_t tkg_bootloader_image[];
extern const uint32_t tkg_bootloader_size;

/* Expected bootloader version (bcdDevice) of the embedded image.
 * The updater refuses to reboot into bootloader mode if the version read
 * back from the written bootloader does not match. */
#define BTL_EXPECTED_VERSION_MAJOR 0x03U
#define BTL_EXPECTED_VERSION_MINOR 0x50U
#define BTL_EXPECTED_VERSION       ((BTL_EXPECTED_VERSION_MAJOR << 8) | BTL_EXPECTED_VERSION_MINOR)

/* USB device descriptor (bLength 0x12, type 0x01) inside the bootloader
 * image: idVendor 0x1209 (bytes 8-9), idProduct 0xBEBA (bytes 10-11),
 * bcdDevice VERSION_MINOR/VERSION_MAJOR (bytes 12-13). The descriptor is
 * located by scanning the image for the VID/PID pattern. */
#define BTL_USB_DESC_LEN           0x12U
#define BTL_USB_DESC_TYPE          0x01U
#define BTL_USB_VID_L              0x09U
#define BTL_USB_VID_H              0x12U
#define BTL_USB_PID_L              0xBAU
#define BTL_USB_PID_H              0xBEU
#define BTL_USB_VIDPID_OFFSET      8U    /* idVendor/idProduct in descriptor */
#define BTL_BCD_MINOR_DESC_OFFSET  12U   /* bcdDevice low byte  (VERSION_MINOR) */
#define BTL_BCD_MAJOR_DESC_OFFSET  13U   /* bcdDevice high byte (VERSION_MAJOR) */

/* Reboot into bootloader mode (magic word + system reset) */
void reboot_to_bootloader(void);

#endif /* UPDATER_H_ */
