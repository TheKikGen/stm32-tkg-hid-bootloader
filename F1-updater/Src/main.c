/*
 * TKG HID Bootloader - F1 bootloader updater application
 *
 * This application is flashed at 0x08001000 (USER_ADDR), i.e. above the
 * existing TKG HID bootloader. At startup the current bootloader jumps to it;
 * it then rewrites the bootloader area (0x08000000..0x08000FFF) with the new
 * bootloader image embedded in tkg_bootloader_image[], checks the CRC and the
 * bootloader version (bcdDevice read back from the written image), and arms
 * the magic word so the next reset enters bootloader mode.
 *
 * It never writes below 0x08000000 nor above 0x08000FFF.
 */

#include <stm32f10x.h>
#include <system_stm32f10x.h>
#include <stdint.h>
#include <stdbool.h>
#include "updater.h"
#include "config.h"

/* Generated bootloader image (see tools/genupdater.sh):
 * tkg_bootloader_payload[] contains the exact .bin bytes of the target. */
const uint8_t tkg_bootloader_image[] = {
#include "tkg_bootloader_payload.inc"
};
const uint32_t tkg_bootloader_size = sizeof(tkg_bootloader_image);

void Reset_Handler(void);

/* Minimal vector table at 0x08001000, required by the Cortex-M3 */
__attribute__((section(".isr_vector"), used))
const uint32_t isr_vector[] = {
    (uint32_t)(0x20000000UL + 8U * 1024U), /* initial MSP (8 KB SRAM) */
    (uint32_t)Reset_Handler
};

///////////////////////////////////////////////////////////////////////////////
// Delays (SysTick, calibrated with SystemCoreClock)
///////////////////////////////////////////////////////////////////////////////
static void delay_cycles(uint32_t cycles)
{
    SysTick->CTRL = 0;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE | SysTick_CTRL_ENABLE;

    while (cycles) {
        uint32_t chunk = (cycles > 0x00FFFFFFU) ? 0x00FFFFFFU : cycles;
        cycles -= chunk;
        SysTick->LOAD = chunk;
        SysTick->VAL = 0;
        while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG)) {
            ;
        }
    }
    SysTick->CTRL = 0;
}

void delay_ms(uint32_t ms)
{
    uint32_t cyclesPerMs = SystemCoreClock / 1000U;
    if (cyclesPerMs == 0) cyclesPerMs = 72000U;
    while (ms--) {
        delay_cycles(cyclesPerMs);
    }
}

void delay_us(uint32_t us)
{
    uint32_t ticksPerUs = SystemCoreClock / 1000000U;
    uint32_t cycles = (ticksPerUs ? ticksPerUs : 1U) * us;
    if (cycles < us) {
        delay_ms(us / 1000U);
        return;
    }
    delay_cycles(cycles);
}

///////////////////////////////////////////////////////////////////////////////
// Flash helpers (F1 FPEC)
///////////////////////////////////////////////////////////////////////////////
static int flash_unlock(void)
{
    if (READ_BIT(FLASH->CR, FLASH_CR_LOCK)) {
        WRITE_REG(FLASH->KEYR, FLASH_KEY1);
        WRITE_REG(FLASH->KEYR, FLASH_KEY2);
    }
    return READ_BIT(FLASH->CR, FLASH_CR_LOCK) ? -1 : 0;
}

static void flash_lock(void)
{
    SET_BIT(FLASH->CR, FLASH_CR_LOCK);
}

static int flash_wait(void)
{
    uint32_t timeout = 1000000U;
    while (READ_BIT(FLASH->SR, FLASH_SR_BSY)) {
        if (--timeout == 0) return -1;
    }
    return 0;
}

static void flash_clear_flags(void)
{
    WRITE_REG(FLASH->SR, FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR);
}

int flash_erase_page(uint32_t addr, uint32_t page_size)
{
    (void)page_size;

    if (flash_unlock() != 0) return -1;
    if (flash_wait() != 0)   return -2;
    flash_clear_flags();

    SET_BIT(FLASH->CR, FLASH_CR_PER);
    WRITE_REG(FLASH->AR, addr);
    SET_BIT(FLASH->CR, FLASH_CR_STRT);
    if (flash_wait() != 0) return -3;
    CLEAR_BIT(FLASH->CR, FLASH_CR_PER);

    if (READ_BIT(FLASH->SR, FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) {
        flash_clear_flags();
        flash_lock();
        return -4;
    }
    flash_lock();
    return 0;
}

int flash_program_page(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (flash_unlock() != 0) return -1;
    if (flash_wait() != 0)   return -2;
    flash_clear_flags();

    SET_BIT(FLASH->CR, FLASH_CR_PG);

    const uint16_t *src = (const uint16_t *)data;
    volatile uint16_t *dst = (volatile uint16_t *)addr;
    uint32_t count = (len + 1U) / 2U;

    for (uint32_t i = 0; i < count; i++) {
        dst[i] = src[i];
        if (flash_wait() != 0) {
            CLEAR_BIT(FLASH->CR, FLASH_CR_PG);
            flash_lock();
            return -3;
        }
        if (READ_BIT(FLASH->SR, FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) {
            CLEAR_BIT(FLASH->CR, FLASH_CR_PG);
            flash_clear_flags();
            flash_lock();
            return -4;
        }
    }
    CLEAR_BIT(FLASH->CR, FLASH_CR_PG);
    flash_lock();
    return 0;
}

///////////////////////////////////////////////////////////////////////////////
// CRC32 (simple, bitwise) used to verify the written bootloader
///////////////////////////////////////////////////////////////////////////////
uint32_t flash_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 1U) crc = (crc >> 1) ^ 0xEDB88320U;
            else          crc >>= 1;
        }
    }
    return ~crc;
}

///////////////////////////////////////////////////////////////////////////////
// Reboot into the bootloader (magic word in BKP->DR10 + system reset)
///////////////////////////////////////////////////////////////////////////////
void reboot_to_bootloader(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_BKPEN | RCC_APB1ENR_PWREN);
    SET_BIT(PWR->CR, PWR_CR_DBP);

    WRITE_REG(BKP->DR10, MAGIC_WORD1);

    CLEAR_BIT(PWR->CR, PWR_CR_DBP);
    CLEAR_BIT(RCC->APB1ENR, RCC_APB1ENR_BKPEN | RCC_APB1ENR_PWREN);

    NVIC_SystemReset();
    for (;;);
}

///////////////////////////////////////////////////////////////////////////////
// Locate the USB device descriptor in an image and return its bcdDevice
// (VERSION_MINOR in low byte, VERSION_MAJOR in high byte).
///////////////////////////////////////////////////////////////////////////////
static int find_bcd_device(const uint8_t *img, uint32_t size, uint16_t *version)
{
    for (uint32_t i = 0; i + BTL_USB_VIDPID_OFFSET + 4U <= size; i++) {
        if (img[i] == BTL_USB_DESC_LEN && img[i + 1U] == BTL_USB_DESC_TYPE &&
            img[i + BTL_USB_VIDPID_OFFSET] == BTL_USB_VID_L &&
            img[i + BTL_USB_VIDPID_OFFSET + 1U] == BTL_USB_VID_H &&
            img[i + BTL_USB_VIDPID_OFFSET + 2U] == BTL_USB_PID_L &&
            img[i + BTL_USB_VIDPID_OFFSET + 3U] == BTL_USB_PID_H) {
            *version = (uint16_t)(img[i + BTL_BCD_MINOR_DESC_OFFSET] |
                                  (img[i + BTL_BCD_MAJOR_DESC_OFFSET] << 8));
            return 0;
        }
    }
    return -1;
}

///////////////////////////////////////////////////////////////////////////////
// Main entry
///////////////////////////////////////////////////////////////////////////////
static int write_bootloader(void)
{
    uint32_t page_size = IS_HIGH_DENSITY ? 2048U : 1024U;
    uint32_t size = tkg_bootloader_size;

    if (size == 0 || size > BTL_MAX_SIZE) return -1;

    /* The bootloader image is not a multiple of the Flash page size (e.g.
     * 3172 bytes on a 1024-byte page). Erase/write whole pages, padding the
     * last one with 0xFF (erased Flash value). */
    for (uint32_t off = 0; off < size; off += page_size) {
        uint8_t page_buf[2048];
        uint32_t remaining = size - off;
        uint32_t chunk_len = (remaining < page_size) ? remaining : page_size;

        for (uint32_t i = 0; i < page_size; i++) {
            page_buf[i] = (i < chunk_len) ? tkg_bootloader_image[off + i] : 0xFFU;
        }

        if (flash_erase_page(BTL_ADDR + off, page_size) != 0) return -3;
        if (flash_program_page(BTL_ADDR + off, page_buf, page_size) != 0) return -4;
    }

    /* Verify what was written */
    if (flash_crc32(tkg_bootloader_image, size) !=
        flash_crc32((const uint8_t *)BTL_ADDR, size)) {
        return -5;
    }

    /* Verify the bootloader version read back from the written image.
     * Scan the image for the USB device descriptor (VID 0x1209 / PID 0xBEBA)
     * and read its bcdDevice bytes (VERSION_MINOR then VERSION_MAJOR). */
    {
        uint16_t version = 0;
        if (find_bcd_device((const uint8_t *)BTL_ADDR, size, &version) != 0) {
            return -6;
        }
        if (version != BTL_EXPECTED_VERSION) {
            return -7;
        }
        uint16_t src_version = 0;
        if (find_bcd_device(tkg_bootloader_image, size, &src_version) != 0 ||
            src_version != version) {
            return -8;
        }
    }
    return 0;
}

void Reset_Handler(void)
{
    /* Initialize .data and .bss (no startup file): SystemCoreClock and the
     * clock prescaler tables live in .data and must be copied from Flash. */
    extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
    for (uint32_t *src = &_sidata, *dst = &_sdata; dst < &_edata; ) {
        *dst++ = *src++;
    }
    for (uint32_t *dst = &_sbss; dst < &_ebss; ) {
        *dst++ = 0;
    }

    SystemInit();
    /* system_stm32f10x.c hardcodes VECT_TAB_OFFSET 0x0, so relocate the
     * vector table to this application base ourselves. */
    SCB->VTOR = APP_BASE_ADDR;
    SystemCoreClockUpdate();
    led_init();
    led_set(0);

    /* Signal start: 3 fast blinks */
    for (uint32_t i = 0; i < 3; i++) {
        led_set(1); delay_ms(50);
        led_set(0); delay_ms(50);
    }

    int rc = write_bootloader();

    if (rc == 0) {
        /* Success + version verified: slow blink (300 ms ON/OFF) for a
         * few cycles, then enter bootloader mode. */
        for (uint32_t i = 0; i < 3; i++) {
            led_set(1); delay_ms(300);
            led_set(0); delay_ms(300);
        }
        reboot_to_bootloader();
    } else {
        /* Error (write/CRC/version): fast endless blink, do not reset.
         * The already-installed bootloader is not rebooted into. */
        for (;;) {
            led_set(1); delay_ms(100);
            led_set(0); delay_ms(100);
        }
    }
}
