#ifndef __CONFIG_H
#define __CONFIG_H

#include "stm32f4xx.h"

#if defined TARGET_GENERIC_PC13
    /* BlackPill F401 / F411 (PC13 LED, active LOW) */
    #define LED1_CLOCK_ENABLE   (RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN)
    #define LED1_CLOCK_DISABLE  (RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIOCEN)
    #define LED1_INIT           do { \
                                    GPIOC->MODER &= ~(3U << (13 * 2)); \
                                    GPIOC->MODER |= (1U << (13 * 2)); \
                                } while(0)
    #define LED1_ON             (GPIOC->BSRR = GPIO_BSRR_BR13)
    #define LED1_OFF            (GPIOC->BSRR = GPIO_BSRR_BS13)

#elif defined TARGET_DISCOVERY_F407
    /* STM32F4-Discovery (PD12 Green LED, active HIGH) */
    #define LED1_CLOCK_ENABLE   (RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN)
    #define LED1_CLOCK_DISABLE  (RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIODEN)
    #define LED1_INIT           do { \
                                    GPIOD->MODER &= ~(3U << (12 * 2)); \
                                    GPIOD->MODER |= (1U << (12 * 2)); \
                                } while(0)
    #define LED1_ON             (GPIOD->BSRR = GPIO_BSRR_BS12)
    #define LED1_OFF            (GPIOD->BSRR = GPIO_BSRR_BR12)

#elif defined TARGET_GENERIC_PA1
    /* Generic PA1 LED (active HIGH) */
    #define LED1_CLOCK_ENABLE   (RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN)
    #define LED1_CLOCK_DISABLE  (RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIOAEN)
    #define LED1_INIT           do { \
                                    GPIOA->MODER &= ~(3U << (1 * 2)); \
                                    GPIOA->MODER |= (1U << (1 * 2)); \
                                } while(0)
    #define LED1_ON             (GPIOA->BSRR = GPIO_BSRR_BS1)
    #define LED1_OFF            (GPIOA->BSRR = GPIO_BSRR_BR1)

#else
    /* Default fallback: PC13 */
    #define LED1_CLOCK_ENABLE   (RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN)
    #define LED1_CLOCK_DISABLE  (RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIOCEN)
    #define LED1_INIT           do { \
                                    GPIOC->MODER &= ~(3U << (13 * 2)); \
                                    GPIOC->MODER |= (1U << (13 * 2)); \
                                } while(0)
    #define LED1_ON             (GPIOC->BSRR = GPIO_BSRR_BR13)
    #define LED1_OFF            (GPIOC->BSRR = GPIO_BSRR_BS13)
#endif

/* STM32F4 OTG FS has internal software-controlled pullup via DCTL.SDIS */
#define DISC_LOW
#define DISC_HIGH

#endif /* __CONFIG_H */
