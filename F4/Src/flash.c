#include "stm32f4xx.h"
#include "flash.h"

void FLASH_Unlock(void)
{
    while (FLASH->SR & FLASH_SR_BSY);
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123U;
        FLASH->KEYR = 0xCDEF89ABU;
    }
}

void FLASH_Lock(void)
{
    while (FLASH->SR & FLASH_SR_BSY);
    FLASH->CR |= FLASH_CR_LOCK;
}

static uint8_t FLASH_GetSector(uint32_t address)
{
    if (address < 0x08004000) return 0;
    if (address < 0x08008000) return 1;
    if (address < 0x0800C000) return 2;
    if (address < 0x08010000) return 3;
    if (address < 0x08020000) return 4;
    if (address < 0x08040000) return 5;
    if (address < 0x08060000) return 6;
    if (address < 0x08080000) return 7;
    if (address < 0x080A0000) return 8;
    if (address < 0x080C0000) return 9;
    if (address < 0x080E0000) return 10;
    return 11;
}

static bool FLASH_IsSectorStart(uint32_t address)
{
    return (address == 0x08004000 || address == 0x08008000 ||
            address == 0x0800C000 || address == 0x08010000 ||
            address == 0x08020000 || address == 0x08040000 ||
            address == 0x08060000 || address == 0x08080000 ||
            address == 0x080A0000 || address == 0x080C0000 ||
            address == 0x080E0000);
}

void FLASH_EraseSector(uint8_t sector)
{
    while (FLASH->SR & FLASH_SR_BSY);
    /* Clear flags */
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR;

    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PSIZE_1; /* 32-bit programming parallelism */
    FLASH->CR &= ~FLASH_CR_SNB;
    FLASH->CR |= FLASH_CR_SER | ((uint32_t)sector << FLASH_CR_SNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    while (FLASH->SR & FLASH_SR_BSY);
    FLASH->CR &= ~FLASH_CR_SER;
}

void FLASH_WriteBlock(uint32_t address, const uint8_t *data, uint32_t size)
{
    FLASH_Unlock();

    /* Erase sector if we are at a sector start */
    if (FLASH_IsSectorStart(address)) {
        FLASH_EraseSector(FLASH_GetSector(address));
    }

    while (FLASH->SR & FLASH_SR_BSY);
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR;

    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PSIZE_1; /* 32-bit word */
    FLASH->CR |= FLASH_CR_PG;

    for (uint32_t i = 0; i < size; i += 4) {
        uint32_t word = *(const uint32_t *)(data + i);
        *(volatile uint32_t *)(address + i) = word;
        while (FLASH->SR & FLASH_SR_BSY);
    }

    FLASH->CR &= ~FLASH_CR_PG;
    FLASH_Lock();
}
