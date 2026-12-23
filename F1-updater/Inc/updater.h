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

/* Bootloader image embedded in the updater (generated .h) */
extern const uint8_t tkg_bootloader_image[];
extern const uint32_t tkg_bootloader_size;

/* Reboot into bootloader mode (magic word + system reset) */
void reboot_to_bootloader(void);

#endif /* UPDATER_H_ */
