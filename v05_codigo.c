/* V05 - Prueba de las salidas PWM del robozumo, sin motores conectados.
 * CH1 del R8EF -> PC8, CH2 -> PC9, en modo PWM (LED rojo).
 * Mide PE9/PE11 para CH1 y PE13/PE14 para CH2 con osciloscopio.
 * PE7 y PE8 se mantienen en bajo. NO conectar la batería de los motores.
 * La captura RC y el brillo de los LEDs se conservan.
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


/* Banco de prueba TIM1: solo aparecen señales en los pines RPWM y LPWM.
 * Los pines EN de los dos módulos permanecen en bajo.
 */

#define TIM1_BASE_BTS              0x40010000UL
#define OFFSET_BDTR                0x44UL
#define PWM_MOTOR_HZ               10000UL
#define PWM_MOTOR_CUENTAS          (RELOJ_HZ / PWM_MOTOR_HZ)
#define POTENCIA_MAX_MIL           350U     /* 35 % al probar; 1000 equivale a 100 %. */
#define PWM_MODO_1_DOS             ((UINT32_C(6) << 4) | BIT(3) | \
                                    (UINT32_C(6) << 12) | BIT(11))
#define ENABLE_MOTOR_1             BIT(7)
#define ENABLE_MOTOR_2             BIT(8)

_Static_assert(POTENCIA_MAX_MIL > 0U && POTENCIA_MAX_MIL <= 1000U,
               "POTENCIA_MAX_MIL debe estar entre 1 y 1000");

volatile int16_t pwm_prueba_ch1;
volatile int16_t pwm_prueba_ch2;

static void bts_init(void)
{
    ADDR_RCC_AHB1ENR->gpioe_en = 1U;
    (void)ADDR_RCC_AHB1ENR->gpioe_en;

    /* EN bajos antes de configurar los pines como salidas. */
    REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_BSRR) = (ENABLE_MOTOR_1 | ENABLE_MOTOR_2) << 16;
    REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_OTYPER) &=
        ~(ENABLE_MOTOR_1 | ENABLE_MOTOR_2 | BIT(9) | BIT(11) | BIT(13) | BIT(14));
    ADDR_GPIOE_MODER->moder7 = 1U;
    ADDR_GPIOE_MODER->moder8 = 1U;

    /* TIM1 PWM modo 1, activo alto: 16 MHz / 1600 = 10 kHz. */
    REG32(ADDR_RCC_BASE + 0x44UL) |= BIT(0);       /* APB2ENR.TIM1EN. */
    (void)REG32(ADDR_RCC_BASE + 0x44UL);
    REG32(ADDR_RCC_BASE + 0x24UL) |= BIT(0);
    REG32(ADDR_RCC_BASE + 0x24UL) &= ~BIT(0);
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_PSC) = 0U;
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_ARR) = PWM_MOTOR_CUENTAS - 1UL;
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_CCMR1) = PWM_MODO_1_DOS;
    TIM_REG(TIM1_BASE_BTS, OFFSET_CCMR2) = PWM_MODO_1_DOS;
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_CCR1) = 0U;
    TIM_REG(TIM1_BASE_BTS, OFFSET_CCR2) = 0U;
    TIM_REG(TIM1_BASE_BTS, OFFSET_CCR3) = 0U;
    TIM_REG(TIM1_BASE_BTS, OFFSET_CCR4) = 0U;
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_EGR) = BIT(0);
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_CCER) = BIT(0) | BIT(4) | BIT(8) | BIT(12);
    TIM_REG(TIM1_BASE_BTS, OFFSET_BDTR) = BIT(15);  /* MOE: habilita salidas TIM1. */
    TIM_REG(TIM1_BASE_BTS, TIM_OFFSET_CR1) = BIT(7) | BIT(0);

    ADDR_GPIOE_AFRH->AFRH9  = 1U;
    ADDR_GPIOE_AFRH->AFRH11 = 1U;
    ADDR_GPIOE_AFRH->AFRH13 = 1U;
    ADDR_GPIOE_AFRH->AFRH14 = 1U;
    ADDR_GPIOE_MODER->moder9  = 2U;
    ADDR_GPIOE_MODER->moder11 = 2U;
    ADDR_GPIOE_MODER->moder13 = 2U;
    ADDR_GPIOE_MODER->moder14 = 2U;
}

static int16_t bts_orden(const Canal *canal, uint16_t pulso_us, uint16_t brillo)
{
    /* Reusa la zona muerta y calibración de los LED. El signo da el sentido. */
    const uint16_t orden = (uint16_t)((uint32_t)brillo * POTENCIA_MAX_MIL /
                                      PWM_LED_CUENTAS);
    return pulso_us < canal->neutro_us ? -(int16_t)orden : (int16_t)orden;
}

static void pwm_prueba(uint32_t rpwm, uint32_t lpwm, int16_t orden)
{
    const uint32_t magnitud = (uint32_t)(orden < 0 ? -orden : orden);
    const uint32_t ccr = magnitud * PWM_MOTOR_CUENTAS / 1000U;
    TIM_REG(TIM1_BASE_BTS, rpwm) = orden > 0 ? ccr : 0U;
    TIM_REG(TIM1_BASE_BTS, lpwm) = orden < 0 ? ccr : 0U;
}

int main(void)
{
    Lectura lectura1 = {0};
    Lectura lectura2 = {0};
    reloj_init();
    temporizadores_init();
    pines_init();
    bts_init();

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

        /* Sin excepción, las dos habilitaciones permanecen desactivadas. */
        REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_BSRR) =
            (ENABLE_MOTOR_1 | ENABLE_MOTOR_2) << 16;
        const int16_t orden1 = bts_orden(&canal1, lectura1.ancho_us, verde);
        const int16_t orden2 = bts_orden(&canal2, lectura2.ancho_us, naranja);
        pwm_prueba(TIM_OFFSET_CCR1, OFFSET_CCR2, orden1);
        pwm_prueba(OFFSET_CCR3, OFFSET_CCR4, orden2);
        pwm_prueba_ch1 = orden1;
        pwm_prueba_ch2 = orden2;
    }
}
