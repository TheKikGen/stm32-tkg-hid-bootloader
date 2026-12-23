#ifndef COMMON_H_
#define COMMON_H_

#include <stdint.h>
#include <stdbool.h>

/* Firmware version : 3.5 (bcdDevice = 0x0350) */
#define VERSION_MAJOR 0x03
#define VERSION_MINOR 0x50

#define FLASH_BASE_ADDR            ((uint32_t)0x08000000)
#define SRAM_BASE_ADDR             ((uint32_t)0x20000000)

/* On STM32F4, Sector 0 is 16 KB (0x4000). User code starts at Sector 1: 0x08004000 */
#ifndef USER_ADDR
#define USER_ADDR                  (FLASH_BASE_ADDR + 0x4000)
#endif

/* Flash size register on STM32F4 (returns size in KB, e.g. 256, 512, 1024) */
#define FLASH_SIZE_REG             ((uint16_t *)0x1FFF7A22)

/* Initial Stack Pointer verification: must point inside SRAM (0x20000000) or CCMRAM (0x10000000) */
#define CHECK_USER_CODE(addr) \
    (((*(volatile uint32_t *) (addr)) & 0xFFFC0000) != SRAM_BASE_ADDR && \
     ((*(volatile uint32_t *) (addr)) & 0xFFFE0000) != 0x10000000)

#define MAGIC_WORD1                0x424C

static inline void delay_cycles(uint32_t count) {
    while (count--) {
        __asm__ volatile ("nop");
    }
}

#define SLEEP_M(ms) delay_cycles((uint32_t)(ms) * (SystemCoreClock / 8000))
#define SLEEP_S(s)  SLEEP_M((s) * 1000)

typedef enum {
    BTL_WAITING  = 0,
    BTL_STARTED  = 1,
    BTL_FLASHING = 2,
    BTL_END      = 3,
} BootloaderState_t;

typedef enum {
    CMD_START       = 0,
    CMD_END         = 1,
    CMD_ACK         = 2,
    CMD_INFO        = 3,
    CMD_PAGE_OFFSET = 4,
    CMD_SIMUL       = 5,
    CMD_NOT_A_CMD   = 0xFF
} BTLCommand_t;

#endif /* COMMON_H_ */
