#ifndef UPDATER_CONFIG_H_
#define UPDATER_CONFIG_H_

#include "stm32f10x.h"

/* LED used for progress/status indication.
 * Supported targets (same set as the F1 bootloader):
 *   TARGET_GENERIC_F103_PC13 (default), TARGET_MAPLE_MINI,
 *   TARGET_GENERIC_F103_PA1 ... etc.
 */
#if defined TARGET_MAPLE_MINI
    #define LED_PORT            GPIOB
    #define LED_PIN             1
    #define LED_CLOCK           RCC_APB2ENR_IOPBEN
    #define LED_ON_LEVEL        1
#elif defined TARGET_GENERIC_F103_PA1
    #define LED_PORT            GPIOA
    #define LED_PIN             1
    #define LED_CLOCK           RCC_APB2ENR_IOPAEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PB9
    #define LED_PORT            GPIOB
    #define LED_PIN             9
    #define LED_CLOCK           RCC_APB2ENR_IOPBEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PE2
    #define LED_PORT            GPIOE
    #define LED_PIN             2
    #define LED_CLOCK           RCC_APB2ENR_IOPEEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PA9
    #define LED_PORT            GPIOA
    #define LED_PIN             9
    #define LED_CLOCK           RCC_APB2ENR_IOPAEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PE5
    #define LED_PORT            GPIOE
    #define LED_PIN             5
    #define LED_CLOCK           RCC_APB2ENR_IOPEEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PB7
    #define LED_PORT            GPIOB
    #define LED_PIN             7
    #define LED_CLOCK           RCC_APB2ENR_IOPBEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PB0
    #define LED_PORT            GPIOB
    #define LED_PIN             0
    #define LED_CLOCK           RCC_APB2ENR_IOPBEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PB12
    #define LED_PORT            GPIOB
    #define LED_PIN             12
    #define LED_CLOCK           RCC_APB2ENR_IOPBEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PD1
    #define LED_PORT            GPIOD
    #define LED_PIN             1
    #define LED_CLOCK           RCC_APB2ENR_IOPDEN
    #define LED_ON_LEVEL        0
#elif defined TARGET_GENERIC_F103_PD2
    #define LED_PORT            GPIOD
    #define LED_PIN             2
    #define LED_CLOCK           RCC_APB2ENR_IOPDEN
    #define LED_ON_LEVEL        0
#else
    /* Generic PC13 (BluePill) default: active LOW */
    #define LED_PORT            GPIOC
    #define LED_PIN             13
    #define LED_CLOCK           RCC_APB2ENR_IOPCEN
    #define LED_ON_LEVEL        0
#endif

static inline void led_init(void)
{
    /* Enable port clock, configure pin as push-pull output 2 MHz */
    SET_BIT(RCC->APB2ENR, LED_CLOCK);
    if (LED_PIN >= 8) {
        uint32_t shift = (LED_PIN - 8) * 4;
        MODIFY_REG(LED_PORT->CRH, (0xFU << shift), (0x2U << shift));
    } else {
        uint32_t shift = LED_PIN * 4;
        MODIFY_REG(LED_PORT->CRL, (0xFU << shift), (0x2U << shift));
    }
}

static inline void led_set(int on)
{
#if LED_ON_LEVEL
    if (on) WRITE_REG(LED_PORT->BSRR, (1U << LED_PIN));
    else    WRITE_REG(LED_PORT->BSRR, (1U << (LED_PIN + 16)));
#else
    if (on) WRITE_REG(LED_PORT->BSRR, (1U << (LED_PIN + 16)));
    else    WRITE_REG(LED_PORT->BSRR, (1U << LED_PIN));
#endif
}

#endif /* UPDATER_CONFIG_H_ */
