#ifndef FLASH_H_
#define FLASH_H_

#include <stdint.h>
#include <stdbool.h>

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_EraseSector(uint8_t sector);
void FLASH_WriteBlock(uint32_t address, const uint8_t *data, uint32_t size);

#endif /* FLASH_H_ */
