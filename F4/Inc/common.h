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

/* Highest Flash address of the F4 family (1 MB parts: 0x08000000-0x080FFFFF) */
#define FLASH_END_ADDR             (FLASH_BASE_ADDR + 0x100000U)

/* Initial stack pointer (MSP): must point inside SRAM (0x20000000..) or CCM */
#define IS_VALID_USER_MSP(msp) \
    ( (((uint32_t)(msp) >= SRAM_BASE_ADDR) && ((uint32_t)(msp) <= 0x20020000U)) || \
      (((uint32_t)(msp) >= 0x10000000U) && ((uint32_t)(msp) <= 0x10010000U)) )

/* Reset handler entry: inside the application Flash area (after the
 * bootloader) and with the Thumb bit set. */
#define IS_VALID_USER_RESET(reset) \
    ( ((uint32_t)(reset) >= USER_ADDR) && \
      ((uint32_t)(reset) < FLASH_END_ADDR) && \
      (((uint32_t)(reset) & 1U) == 1U) )

/* Check if a valid user application is present: MSP looks like RAM and the
 * Reset handler is a valid Flash address (blank Flash 0xFFFFFFFF fails). */
#define CHECK_USER_CODE(addr) \
    ( !IS_VALID_USER_MSP(*(volatile uint32_t *)(addr)) || \
      !IS_VALID_USER_RESET(*(volatile uint32_t *)((addr) + 4U)) )

#define MAGIC_WORD1                0x424C

/* SysTick based delay, calibrated with SystemCoreClock (same scheme as F1) */
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#define SLEEP_U(us) delay_us((uint32_t)(us))
#define SLEEP_M(ms) delay_ms((uint32_t)(ms))
#define SLEEP_S(s)  delay_ms((uint32_t)((s) * 1000U))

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
