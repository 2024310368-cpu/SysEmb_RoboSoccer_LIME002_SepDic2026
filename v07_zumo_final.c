/* V07 - Megazumo: firmware de integración STM32F407 + R8EF + BTS7960.
 * Estado: implementación propuesta; control físico de motores pendiente de validar.
 * Prueba inicial: salidas de motor deshabilitadas por software.
 * CH5 señal -> PC8 -> LED verde PD12. CH7 señal -> PC9 -> LED naranja PD13.
 * CH1/CH2 en las variables representan entradas lógicas 1/2, no el número RC.
 * Receptor y STM32 deben compartir GND. Estos pines leen señal lógica RC;
 * no se conectan a un motor ni a las salidas de potencia de su driver.
 * Sustituye el main.c viejo por este archivo. Usar stm32f407g.h de clase.
 */

#include <stdint.h>
#include "stm32f407g.h"

/* Activar únicamente tras verificar conexiones, niveles y driver, sin Arduino
 * conectado a las mismas entradas. De fábrica: prueba de LEDs y órdenes RC. */
#define HABILITAR_MOTORES 0U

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

/* Selecciona HSI y fija divisores para que los tiempos PWM sean reproducibles. */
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

/* Guarda el instante de inicio del pulso, sin bloquear el programa. */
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

/* Descarta pulsos incompletos y mediciones antiguas. */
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

/* Normaliza el desplazamiento absoluto del mando a 0..1000. */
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


/* Interfaz propuesta para dos módulos IBT-2 (BTS7960), un motor por canal RC.
 * PC8, PC9, TIM3, TIM8 y PWM de los LEDs TIM4 no se modifican.
 *
 * Módulo 1: PE9 -> RPWM, PE11 -> LPWM, PE7 -> R_EN y L_EN.
 * Módulo 2: PE13 -> RPWM, PE14 -> LPWM, PE8 -> R_EN y L_EN.
 * Usa adaptación de nivel si el módulo no garantiza entradas de 3.3 V
 * (p. ej., un 74AHCT244 a 5 V). Pon pulldowns en las señales para que
 * permanezcan en 0 al arrancar o reiniciar la STM32. Comparte GND.
 * El VCC lógico y la potencia de los motores no salen de la STM32.
 * No conectes los pines RPWM/LPWM/EN a otro controlador simultáneamente.
 * Configura el fail-safe del radio en neutro para ambos canales, no en HOLD.
 */

#define TIM1_BASE_BTS              0x40010000UL
#define TIM2_BASE_BTS              0x40000000UL
#define OFFSET_BDTR                0x44UL
#define PWM_MOTOR_HZ               10000UL
#define PWM_MOTOR_CUENTAS          (RELOJ_HZ / PWM_MOTOR_HZ)
#define POTENCIA_MAX_MIL           350U     /* 35 % al probar; 1000 equivale a 100 %. */
#define NEUTRO_ARMADO_US           500000UL
#define PAUSA_INVERSION_US         120000UL
#define PWM_MODO_1_DOS             ((UINT32_C(6) << 4) | BIT(3) | \
                                    (UINT32_C(6) << 12) | BIT(11))
#define ENABLE_MOTOR_1             BIT(7)
#define ENABLE_MOTOR_2             BIT(8)

_Static_assert(POTENCIA_MAX_MIL > 0U && POTENCIA_MAX_MIL <= 1000U,
               "POTENCIA_MAX_MIL debe estar entre 1 y 1000");

volatile uint8_t bts_armado;
volatile int16_t bts_motor_1;
volatile int16_t bts_motor_2;

typedef struct {
    uint32_t desde_neutro_us;
    uint8_t contando_neutro;
    uint8_t armado;
} ArmadoBTS;

typedef struct {
    uint32_t inicio_paro_us;
    int8_t sentido_activo;
    int8_t ultimo_sentido;
} MotorBTS;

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

    /* TIM2 cuenta microsegundos en 32 bits; no interfiere con la captura. */
    REG32(ADDR_RCC_BASE + 0x40UL) |= BIT(0);       /* APB1ENR.TIM2EN. */
    (void)REG32(ADDR_RCC_BASE + 0x40UL);
    REG32(ADDR_RCC_BASE + 0x20UL) |= BIT(0);
    REG32(ADDR_RCC_BASE + 0x20UL) &= ~BIT(0);
    TIM_REG(TIM2_BASE_BTS, TIM_OFFSET_PSC) = (RELOJ_HZ / TIC_HZ) - 1UL;
    TIM_REG(TIM2_BASE_BTS, TIM_OFFSET_ARR) = UINT32_MAX;
    TIM_REG(TIM2_BASE_BTS, TIM_OFFSET_EGR) = BIT(0);
    TIM_REG(TIM2_BASE_BTS, TIM_OFFSET_CR1) = BIT(0);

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

/* Exige ambos mandos en neutro durante medio segundo antes de habilitar. */
static uint8_t bts_verificar_armado(ArmadoBTS *e, uint16_t pulso1, uint16_t pulso2,
                                     int16_t orden1, int16_t orden2, uint32_t ahora)
{
    if (pulso1 == 0U || pulso2 == 0U) {
        e->armado = 0U;
        e->contando_neutro = 0U;
    } else if (!e->armado) {
        if (orden1 != 0 || orden2 != 0) {
            e->contando_neutro = 0U;
        } else if (!e->contando_neutro) {
            e->desde_neutro_us = ahora;
            e->contando_neutro = 1U;
        } else if ((uint32_t)(ahora - e->desde_neutro_us) >= NEUTRO_ARMADO_US) {
            e->armado = 1U;
        }
    }
    return e->armado;
}

/* Introduce una pausa al cambiar de sentido para evitar inversiones bruscas. */
static int16_t bts_control_inversion(MotorBTS *m, int16_t orden, uint32_t ahora)
{
    const int8_t sentido = orden > 0 ? 1 : (orden < 0 ? -1 : 0);

    if (m->sentido_activo != 0 && m->sentido_activo != sentido) {
        m->ultimo_sentido = m->sentido_activo;
        m->sentido_activo = 0;
        m->inicio_paro_us = ahora;
        return 0;
    }
    if (m->ultimo_sentido != 0 &&
        (uint32_t)(ahora - m->inicio_paro_us) >= PAUSA_INVERSION_US) {
        m->ultimo_sentido = 0;
    }
    if (sentido == 0 || m->ultimo_sentido == -sentido) {
        return 0;
    }
    m->sentido_activo = sentido;
    return orden;
}

static void bts_aplicar(uint32_t en, uint32_t rpwm, uint32_t lpwm, int16_t orden)
{
    const uint32_t magnitud = (uint32_t)(orden < 0 ? -orden : orden);
    const uint32_t ccr = magnitud * PWM_MOTOR_CUENTAS / 1000U;

    if (ccr == 0U) {
        /* Primero inhabilita el puente, luego limpia ambos PWM. */
        REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_BSRR) = en << 16;
        TIM_REG(TIM1_BASE_BTS, rpwm) = 0U;
        TIM_REG(TIM1_BASE_BTS, lpwm) = 0U;
    } else {
        if (orden > 0) {
            TIM_REG(TIM1_BASE_BTS, lpwm) = 0U;
            TIM_REG(TIM1_BASE_BTS, rpwm) = ccr;
        } else {
            TIM_REG(TIM1_BASE_BTS, rpwm) = 0U;
            TIM_REG(TIM1_BASE_BTS, lpwm) = ccr;
        }
        REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_BSRR) = en;
    }
}

int main(void)
{
    Lectura lectura1 = {0};
    Lectura lectura2 = {0};
    ArmadoBTS seguridad = {0};
    MotorBTS motor1 = {0};
    MotorBTS motor2 = {0};

    reloj_init();
    temporizadores_init();
    pines_init();
    bts_init();

    for (;;) {
        leer_rc(&canal1, &lectura1);
        leer_rc(&canal2, &lectura2);
        const uint16_t verde = calcular_brillo(&canal1, lectura1.ancho_us);
        const uint16_t naranja = calcular_brillo(&canal2, lectura2.ancho_us);
        /* LED encendido en neutro y decreciente al mover su canal.
         * Si se pierde la señal, apagar el indicador correspondiente.
         * No invertir verde/naranja: esas magnitudes alimentan la orden de motor. */
        const uint16_t led1 = lectura1.ancho_us ? PWM_LED_CUENTAS - verde : 0U;
        const uint16_t led2 = lectura2.ancho_us ? PWM_LED_CUENTAS - naranja : 0U;
        TIM_REG(ADDR_TIM4_BASE, TIM_OFFSET_CCR1) = led1;
        TIM_REG(ADDR_TIM4_BASE, OFFSET_CCR2) = led2;
        pulso_ch1_us = lectura1.ancho_us;
        pulso_ch2_us = lectura2.ancho_us;
        brillo_ch1 = led1;
        brillo_ch2 = led2;

        /* La magnitud del mando es independiente del brillo invertido del LED. */
        const uint32_t ahora = TIM_REG(TIM2_BASE_BTS, OFFSET_CNT);
        const int16_t orden1 = bts_orden(&canal1, lectura1.ancho_us, verde);
        const int16_t orden2 = bts_orden(&canal2, lectura2.ancho_us, naranja);
        const uint8_t armado = bts_verificar_armado(&seguridad, lectura1.ancho_us,
            lectura2.ancho_us, orden1, orden2, ahora);
        const int16_t salida1 = bts_control_inversion(&motor1, (HABILITAR_MOTORES && armado) ? orden1 : 0, ahora);
        const int16_t salida2 = bts_control_inversion(&motor2, (HABILITAR_MOTORES && armado) ? orden2 : 0, ahora);
        bts_aplicar(ENABLE_MOTOR_1, TIM_OFFSET_CCR1, OFFSET_CCR2, salida1);
        bts_aplicar(ENABLE_MOTOR_2, OFFSET_CCR3, OFFSET_CCR4, salida2);
        bts_armado = HABILITAR_MOTORES && armado;
        bts_motor_1 = salida1;
        bts_motor_2 = salida2;
    }
}
