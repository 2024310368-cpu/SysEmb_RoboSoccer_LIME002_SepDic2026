/* V04 - Brillo progresivo de los LEDs. STM32F407 Discovery + receptor RadioLink R8EF en modo PWM (LED rojo).
 * CH1 señal -> PC8 -> LED verde PD12. CH2 señal -> PC9 -> LED naranja PD13.
 * Receptor y STM32 deben compartir GND. Estos pines leen señal lógica RC;
 * no se conectan a un motor ni a las salidas de potencia de su driver.
 * Sustituye el main.c viejo por este archivo. Usar stm32f407g.h de clase.
 */

#include "stm32f407g.h"

#define BIT(n)                   (UINT32_C(1) << (n))
#define REG32(addr)              (*(volatile uint32_t *)(uintptr_t)(addr))
#define TIM_REG(base, offset)    REG32((base) + (offset))
#define TIM8_BASE_RC             0x40010400UL
#define OFFSET_CCMR2             0x1CUL
#define OFFSET_CNT               0x24UL
#define OFFSET_CCR2              0x38UL
#define OFFSET_CCR3              0x3CUL
#define OFFSET_CCR4              0x40UL

#define RELOJ_HZ                 16000000UL
#define TIC_HZ                   1000000UL
#define PWM_LED_HZ               1000UL
#define PWM_LED_CUENTAS          (TIC_HZ / PWM_LED_HZ)
#define PULSO_MIN_VALIDO_US      750U
#define PULSO_MAX_VALIDO_US      2250U
#define SIN_PULSO_US             60000U /* Menor que la vuelta del contador: 65536 us. */
#define ZONA_MUERTA_US           50U

/* Ajusta el neutro de cada canal si el trim del control no queda en 1500 us.
 * Un canal sin autocentrado puede configurarse con neutro igual a su mínimo.
 */
#define CH1_MIN_US               1000U
#define CH1_NEUTRO_US            1500U
#define CH1_MAX_US               2000U
#define CH2_MIN_US               1000U
#define CH2_NEUTRO_US            1500U
#define CH2_MAX_US               2000U

#define CC3IF                    BIT(3)
#define CC4IF                    BIT(4)
#define CC3OF                    BIT(11)
#define CC4OF                    BIT(12)
#define FLAGS_CAPTURA            (CC3IF | CC4IF | CC3OF | CC4OF)

/* Variables opcionales para Live Expressions. Brillo: 0 a 1000. */
volatile uint16_t pulso_ch1_us;
volatile uint16_t pulso_ch2_us;
volatile uint16_t brillo_ch1;
volatile uint16_t brillo_ch2;

typedef struct {
    uintptr_t base;
    uint32_t flanco_subida;
    uint32_t ccr_subida;
    uint32_t flanco_bajada;
    uint32_t ccr_bajada;
    uint16_t minimo_us;
    uint16_t neutro_us;
    uint16_t maximo_us;
} Canal;

typedef struct {
    uint16_t inicio_us;
    uint16_t ultimo_us;
    uint16_t ancho_us;
    uint8_t tiene_inicio;
} Lectura;

/* Un temporizador por entrada: captura ambos flancos en registros distintos.
 * TIM3 recibe TI3 desde PC8; TIM8 recibe TI4 desde PC9.
 */
static const Canal canal1 = {
    ADDR_TIM3_BASE, CC3IF, OFFSET_CCR3, CC4IF, OFFSET_CCR4,
    CH1_MIN_US, CH1_NEUTRO_US, CH1_MAX_US
};
static const Canal canal2 = {
    TIM8_BASE_RC, CC4IF, OFFSET_CCR4, CC3IF, OFFSET_CCR3,
    CH2_MIN_US, CH2_NEUTRO_US, CH2_MAX_US
};

static void reloj_init(void)
{
    volatile uint32_t *const cr = &REG32(ADDR_RCC_BASE + 0x00UL);
    volatile uint32_t *const cfgr = &REG32(ADDR_RCC_BASE + 0x08UL);

    *cr |= BIT(0);                                /* HSI de 16 MHz. */
    while ((*cr & BIT(1)) == 0U) { }
    *cfgr &= ~UINT32_C(3);                         /* SYSCLK = HSI. */
    while ((*cfgr & (UINT32_C(3) << 2)) != 0U) { }
    *cfgr &= ~((UINT32_C(15) << 4) | (UINT32_C(7) << 10) |
               (UINT32_C(7) << 13));              /* AHB, APB1 y APB2 = /1. */
}

static void pines_init(void)
{
    ADDR_RCC_AHB1ENR->gpioc_en = 1U;
    ADDR_RCC_AHB1ENR->gpiod_en = 1U;
    (void)ADDR_RCC_AHB1ENR->gpiod_en;

    ADDR_GPIOC_PUPDR->pupdr8 = 0U;
    ADDR_GPIOC_PUPDR->pupdr9 = 0U;
    ADDR_GPIOC_AFRH->AFRH8 = 2U;                  /* PC8: TIM3_CH3. */
    ADDR_GPIOC_AFRH->AFRH9 = 3U;                  /* PC9: TIM8_CH4. */
    ADDR_GPIOC_MODER->moder8 = 2U;
    ADDR_GPIOC_MODER->moder9 = 2U;

    /* LED verde PD12 = TIM4_CH1, naranja PD13 = TIM4_CH2. */
    REG32(ADDR_GPIOD_BASE + GPIO_OFFSET_OTYPER) &= ~(BIT(12) | BIT(13));
    ADDR_GPIOD_PUPDR->pupdr12 = 0U;
    ADDR_GPIOD_PUPDR->pupdr13 = 0U;
    ADDR_GPIOD_AFRH->AFRH12 = 2U;
    ADDR_GPIOD_AFRH->AFRH13 = 2U;
    ADDR_GPIOD_MODER->moder12 = 2U;
    ADDR_GPIOD_MODER->moder13 = 2U;
}

static void temporizadores_init(void)
{
    ADDR_RCC_APB1ENR->tim3en = 1U;
    ADDR_RCC_APB1ENR->tim4en = 1U;
    REG32(ADDR_RCC_BASE + 0x44UL) |= BIT(1);       /* APB2ENR.TIM8EN. */
    (void)ADDR_RCC_APB1ENR->tim4en;
    (void)REG32(ADDR_RCC_BASE + 0x44UL);
    REG32(ADDR_RCC_BASE + 0x20UL) |= BIT(1) | BIT(2); /* APB1RSTR. */
    REG32(ADDR_RCC_BASE + 0x20UL) &= ~(BIT(1) | BIT(2));
    REG32(ADDR_RCC_BASE + 0x24UL) |= BIT(1);          /* APB2RSTR.TIM8RST. */
    REG32(ADDR_RCC_BASE + 0x24UL) &= ~BIT(1);

    /* Con PSC = 15, cada cuenta dura 1 us. */
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_PSC) = (RELOJ_HZ / TIC_HZ) - 1UL;
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_PSC) = (RELOJ_HZ / TIC_HZ) - 1UL;
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_PSC) = (RELOJ_HZ / TIC_HZ) - 1UL;
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_ARR) = UINT16_MAX;
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_ARR) = UINT16_MAX;

    /* TIM3: IC3 directo (TI3/subida), IC4 indirecto (TI3/bajada).
     * TIM8: IC4 directo (TI4/subida), IC3 indirecto (TI4/bajada).
     */
    TIM_REG(ADDR_TIM3_BASE, OFFSET_CCMR2) = BIT(0) | BIT(9);
    TIM_REG(TIM8_BASE_RC, OFFSET_CCMR2) = BIT(1) | BIT(8);
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_EGR) = BIT(0);
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_EGR) = BIT(0);
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_SR) = 0U;
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_SR) = 0U;
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_CCER) = BIT(8) | BIT(12) | BIT(13);
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_CCER) = BIT(8) | BIT(9) | BIT(12);
    TIM_REG(ADDR_TIM3_BASE, TIM_OFFSET_CR1) = BIT(0);
    TIM_REG(TIM8_BASE_RC, TIM_OFFSET_CR1) = BIT(0);

    /* TIM4 PWM modo 1 en ambos LEDs. ARR = 999: PWM de 1 kHz.
     * CCR = 0 apaga; CCR = 1000 enciende al 100 %.
     */
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_ARR) = PWM_LED_CUENTAS - 1UL;
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CCMR1) =
        (UINT32_C(6) << 4) | BIT(3) | (UINT32_C(6) << 12) | BIT(11);
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CCR1) = 0U;
    TIM_REG(ADDR_TIM4_BASE, OFFSET_CCR2) = 0U;
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_EGR) = BIT(0);
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CCER) = BIT(0) | BIT(4);
    TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CR1) = BIT(7) | BIT(0);
}

static void registrar_subida(Lectura *lectura, uint16_t marca)
{
    lectura->inicio_us = marca;
    lectura->tiene_inicio = 1U;
}

static void registrar_bajada(Lectura *lectura, uint16_t marca)
{
    if (lectura->tiene_inicio) {
        /* La resta en 16 bits funciona aunque el contador cruce por cero. */
        const uint16_t ancho = (uint16_t)(marca - lectura->inicio_us);
        lectura->tiene_inicio = 0U;
        if (ancho >= PULSO_MIN_VALIDO_US && ancho <= PULSO_MAX_VALIDO_US) {
            lectura->ancho_us = ancho;
            lectura->ultimo_us = marca;
        }
    }
}

static void revisar_timeout(Lectura *lectura, uint16_t ahora)
{
    if (lectura->tiene_inicio &&
        (uint16_t)(ahora - lectura->inicio_us) > PULSO_MAX_VALIDO_US) {
        lectura->tiene_inicio = 0U;
    }
    if (lectura->ancho_us != 0U &&
        (uint16_t)(ahora - lectura->ultimo_us) >= SIN_PULSO_US) {
        lectura->ancho_us = 0U;
    }
}

static void leer_rc(const Canal *canal, Lectura *lectura)
{
    const uint32_t sr = TIM_REG(canal->base, TIM_OFFSET_SR);
    uint16_t subida = 0U;
    uint16_t bajada = 0U;

    /* Leer el CCR quita su CCxIF. Descartar mediciones si hubo sobrecaptura. */
    if (sr & canal->flanco_subida) {
        subida = (uint16_t)TIM_REG(canal->base, canal->ccr_subida);
    }
    if (sr & canal->flanco_bajada) {
        bajada = (uint16_t)TIM_REG(canal->base, canal->ccr_bajada);
    }
    const uint16_t ahora = (uint16_t)TIM_REG(canal->base, OFFSET_CNT);
    const uint32_t sobrecaptura = (sr | TIM_REG(canal->base, TIM_OFFSET_SR)) &
                                  (CC3OF | CC4OF);
    if (sobrecaptura != 0U) {
        TIM_REG(canal->base, TIM_OFFSET_SR) = FLAGS_CAPTURA & ~sobrecaptura;
        lectura->tiene_inicio = 0U;
        lectura->ancho_us = 0U;
    } else if ((sr & (CC3IF | CC4IF)) == (CC3IF | CC4IF) &&
               (uint16_t)(ahora - bajada) > (uint16_t)(ahora - subida)) {
        /* Si la bajada ya estaba y después llegó otra subida, respeta el orden. */
        registrar_bajada(lectura, bajada);
        registrar_subida(lectura, subida);
    } else {
        if (sr & canal->flanco_subida) {
            registrar_subida(lectura, subida);
        }
        if (sr & canal->flanco_bajada) {
            registrar_bajada(lectura, bajada);
        }
    }
    revisar_timeout(lectura, ahora);
}

static uint16_t calcular_brillo(const Canal *canal, uint16_t ancho_us)
{
    if (ancho_us == 0U) {
        return 0U;
    }
    const int32_t diferencia = (int32_t)ancho_us - (int32_t)canal->neutro_us;
    const int32_t distancia = diferencia < 0 ? -diferencia : diferencia;
    const int32_t recorrido = diferencia < 0 ?
        (int32_t)canal->neutro_us - (int32_t)canal->minimo_us :
        (int32_t)canal->maximo_us - (int32_t)canal->neutro_us;

    if (distancia <= (int32_t)ZONA_MUERTA_US || recorrido <= (int32_t)ZONA_MUERTA_US) {
        return 0U;
    }
    if (distancia >= recorrido) {
        return (uint16_t)PWM_LED_CUENTAS;
    }
    return (uint16_t)((uint32_t)(distancia - (int32_t)ZONA_MUERTA_US) *
                      PWM_LED_CUENTAS / (uint32_t)(recorrido - (int32_t)ZONA_MUERTA_US));
}

int main(void)
{
    Lectura lectura1 = {0};
    Lectura lectura2 = {0};

    reloj_init();
    temporizadores_init();
    pines_init();

    for (;;) {
        leer_rc(&canal1, &lectura1);
        leer_rc(&canal2, &lectura2);
        const uint16_t verde = calcular_brillo(&canal1, lectura1.ancho_us);
        const uint16_t naranja = calcular_brillo(&canal2, lectura2.ancho_us);
        TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CCR1) = verde;
        TIM_REG(ADDR_TIM4_BASE, OFFSET_CCR2) = naranja;
        pulso_ch1_us = lectura1.ancho_us;
        pulso_ch2_us = lectura2.ancho_us;
        brillo_ch1 = verde;
        brillo_ch2 = naranja;
    }
}
