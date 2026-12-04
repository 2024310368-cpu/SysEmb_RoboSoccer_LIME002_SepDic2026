/* V01 - Prueba local de los LEDs de la STM32F407 Discovery.
 * Sin receptor ni motores. Alterna el LED verde PD12 y el naranja PD13.
 * Usar stm32f407g.h de clase.
 */
#include "stm32f407g.h"

#define BIT(n)             (UINT32_C(1) << (n))
#define REG32(addr)        (*(volatile uint32_t *)(uintptr_t)(addr))
#define RELOJ_HSI_HZ       16000000UL
#define LED_VERDE          BIT(12)
#define LED_NARANJA        BIT(13)
#define LEDS               (LED_VERDE | LED_NARANJA)
#define SYSTICK_CTRL       REG32(ADDR_SYSTICK_BASE + STK_OFFSET_CTRL)
#define SYSTICK_LOAD       REG32(ADDR_SYSTICK_BASE + STK_OFFSET_LOAD)
#define SYSTICK_VAL        REG32(ADDR_SYSTICK_BASE + STK_OFFSET_VAL)

static void reloj_init(void)
{
    volatile uint32_t *const cr = &REG32(ADDR_RCC_BASE + 0x00UL);
    volatile uint32_t *const cfgr = &REG32(ADDR_RCC_BASE + 0x08UL);

    *cr |= BIT(0);
    while ((*cr & BIT(1)) == 0U) { }
    *cfgr &= ~UINT32_C(3);
    while ((*cfgr & (UINT32_C(3) << 2)) != 0U) { }
    *cfgr &= ~(UINT32_C(15) << 4); /* AHB = HSI /1. */
}

static void leds_init(void)
{
    ADDR_RCC_AHB1ENR->gpiod_en = 1U;
    (void)ADDR_RCC_AHB1ENR->gpiod_en;

    REG32(ADDR_GPIOD_BASE + GPIO_OFFSET_BSRR) = LEDS << 16;
    REG32(ADDR_GPIOD_BASE + GPIO_OFFSET_OTYPER) &= ~LEDS;
    ADDR_GPIOD_PUPDR->pupdr12 = 0U;
    ADDR_GPIOD_PUPDR->pupdr13 = 0U;
    ADDR_GPIOD_MODER->moder12 = 1U;
    ADDR_GPIOD_MODER->moder13 = 1U;
}

static void esperar_ms(uint32_t ms)
{
    SYSTICK_CTRL = 0U;
    SYSTICK_LOAD = (RELOJ_HSI_HZ / 1000UL) - 1UL;
    SYSTICK_VAL = 0U;
    SYSTICK_CTRL = BIT(2) | BIT(0); /* HCLK, habilitado, sin interrupción. */
    for (uint32_t i = 0U; i < ms; ++i) {
        while ((SYSTICK_CTRL & BIT(16)) == 0U) { }
    }
    SYSTICK_CTRL = 0U;
}

int main(void)
{
    reloj_init();
    leds_init();

    for (;;) {
        REG32(ADDR_GPIOD_BASE + GPIO_OFFSET_BSRR) = (LED_NARANJA << 16) | LED_VERDE;
        esperar_ms(500U);
        REG32(ADDR_GPIOD_BASE + GPIO_OFFSET_BSRR) = (LED_VERDE << 16) | LED_NARANJA;
        esperar_ms(500U);
    }
}
