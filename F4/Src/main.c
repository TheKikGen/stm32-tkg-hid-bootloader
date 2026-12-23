#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>
#include "common.h"
#include "config.h"
#include "usb.h"
#include "hid.h"

void Reset_Handler(void);
void BigJump(void);
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

///////////////////////////////////////////////////////////////////////////////
// SysTick based busy-wait delay, calibrated with SystemCoreClock (HCLK).
// SysTick runs on the core clock without interrupt and uses COUNTFLAG to
// measure down-counts; long delays are split into 24-bit reload chunks.
// For uSec and mSec, use SLEEP_U and SLEEP_M macros.
///////////////////////////////////////////////////////////////////////////////
static void delay_cycles(uint32_t cycles) {
    SysTick->CTRL = 0;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (cycles) {
        uint32_t chunk = (cycles > 0x00FFFFFFU) ? 0x00FFFFFFU : cycles;
        cycles -= chunk;
        SysTick->LOAD = chunk;
        SysTick->VAL = 0;
        while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {
            ;
        }
    }
    SysTick->CTRL = 0;
}

void delay_ms(uint32_t ms) {
    uint32_t cyclesPerMs = SystemCoreClock / 1000U;
    if (cyclesPerMs == 0) cyclesPerMs = 84000U;
    while (ms--) {
        delay_cycles(cyclesPerMs);
    }
}

void delay_us(uint32_t us) {
    uint32_t ticksPerUs = SystemCoreClock / 1000000U;
    uint32_t cycles = (ticksPerUs ? ticksPerUs : 1U) * us;
    if (cycles < us) {
        delay_ms(us / 1000U);
        return;
    }
    delay_cycles(cycles);
}

static void SetSysClock(void)
{
    /* Enable HSE */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t to = 200000;
    while (!(RCC->CR & RCC_CR_HSERDY) && --to);

    if (RCC->CR & RCC_CR_HSERDY) {
        RCC->APB1ENR |= RCC_APB1ENR_PWREN;
        PWR->CR |= PWR_CR_VOS;

        #if defined(STM32F401xC)
        FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_2WS;
        #elif defined(STM32F411xE)
        FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_3WS;
        #elif defined(STM32F407xx)
        FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;
        #else
        FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_2WS;
        #endif

        RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

        #if defined(TARGET_DISCOVERY_F407)
        /* HSE = 8 MHz: PLLM=8, PLLN=336, PLLP=2 (168MHz SYSCLK), PLLQ=7 (48MHz USB) */
        RCC->PLLCFGR = (8U << 0) | (336U << 6) | (((2U >> 1) - 1U) << 16) | RCC_PLLCFGR_PLLSRC_HSE | (7U << 24);
        #elif defined(STM32F411xE)
        /* HSE = 25 MHz: PLLM=25, PLLN=192, PLLP=2 (96MHz SYSCLK), PLLQ=4 (48MHz USB) */
        RCC->PLLCFGR = (25U << 0) | (192U << 6) | (((2U >> 1) - 1U) << 16) | RCC_PLLCFGR_PLLSRC_HSE | (4U << 24);
        #else
        /* F401: HSE = 25 MHz: PLLM=25, PLLN=336, PLLP=4 (84MHz SYSCLK), PLLQ=7 (48MHz USB) */
        RCC->PLLCFGR = (25U << 0) | (336U << 6) | (((4U >> 1) - 1U) << 16) | RCC_PLLCFGR_PLLSRC_HSE | (7U << 24);
        #endif

        RCC->CR |= RCC_CR_PLLON;
        while (!(RCC->CR & RCC_CR_PLLRDY));

        RCC->CFGR &= ~RCC_CFGR_SW;
        RCC->CFGR |= RCC_CFGR_SW_PLL;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
    }
}

void BigJump(void)
{
    __DSB();
    SCB->VTOR = USER_ADDR;

    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;

    for (int i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }

    __set_MSP(*(volatile uint32_t *) USER_ADDR);
    (*(void (**)())(USER_ADDR + 4))();
}

void Reset_Handler(void)
{
    /* Copy data section from FLASH to RAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero out BSS */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0;
    }

    USB_Shutdown();
    SystemInit();
    SetSysClock();
    SystemCoreClockUpdate();

    LED1_CLOCK_ENABLE;
    LED1_INIT;
    LED1_OFF;

    /* Check Magic Word in RTC Backup register BKP0R */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_DBP;
    bool magicHere = (RTC->BKP0R == MAGIC_WORD1);

    BootloaderState = BTL_WAITING;

    bool MustEnterBootloader = (
        CHECK_USER_CODE(USER_ADDR)
        || magicHere
    );

    if (!MustEnterBootloader) {
        /* "Double reset" arming window: while the magic word is stored,
         * any reset during the slow blink sequence (2 s here) enters
         * bootloader mode at the next reset. */
        RTC->BKP0R = MAGIC_WORD1;
        for (uint32_t i = 0; i < 4; i++) {
            LED1_ON;  SLEEP_M(250);
            LED1_OFF; SLEEP_M(250);
        }
    }

    /* Clear magic word */
    RTC->BKP0R = 0;

    /* Relocate vector table to SRAM */
    volatile uint32_t *const ram_vectors = (volatile uint32_t *const) SRAM_BASE_ADDR;
    ram_vectors[0] = 0x20010000;
    ram_vectors[1] = (uint32_t) Reset_Handler;
    ram_vectors[OTG_FS_IRQn + 16] = (uint32_t) OTG_FS_IRQHandler;
    __DSB();
    SCB->VTOR = (uint32_t) ram_vectors;

    USB_Init();

    if (!MustEnterBootloader) {
        for (uint16_t i = 1; i < 15; i++) {
            if (BootloaderState == BTL_STARTED) {
                MustEnterBootloader = true;
                break;
            }
            LED1_ON;  SLEEP_M(100);
            LED1_OFF; SLEEP_M(100);
        }
    }

    if (MustEnterBootloader) {
        while (BootloaderState != BTL_STARTED) {
            LED1_ON;  SLEEP_M(30);
            LED1_OFF; SLEEP_M(30);
        }
        while (BootloaderState != BTL_END) {
            SLEEP_M(20);
        }

        // Let the last USB transfer (checksum reply) complete before
        // shutting the peripheral down, then reboot into user firmware.
        SLEEP_M(500);
        USB_Shutdown();
        SLEEP_M(10);
        NVIC_SystemReset();
    }

    USB_Shutdown();
    SLEEP_M(25);
    LED1_OFF;
    LED1_CLOCK_DISABLE;

    BigJump();
    for (;;);
}

/* Minimal Vector Table */
__attribute__((section(".isr_vector"), used))
const uint32_t isr_vector[] = {
    0x20010000,             /* Initial Stack Pointer (64KB RAM) */
    (uint32_t)Reset_Handler /* Reset Handler */
};
