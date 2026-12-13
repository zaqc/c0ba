/**
 * @file coba_emitter.c
 * @brief Драйвер пьезоизлучателей T1 и T2 ультразвуковой пачки 40 кГц
 */

#include "coba_emitter.h"

/* Конфигурация выводов:
 * TX_EMITTER_1: PE11 (TMR1_CH2)
 * TX_EMITTER_2: PF13 (GPIO Push-Pull / генерация программно-аппаратным стробом)
 */
#define TX1_GPIO_PORT           GPIOE
#define TX1_GPIO_PIN            GPIO_PINS_11
#define TX1_GPIO_CRM            CRM_GPIOE_PERIPH_CLOCK

#define TX2_GPIO_PORT           GPIOF
#define TX2_GPIO_PIN            GPIO_PINS_13
#define TX2_GPIO_CRM            CRM_GPIOF_PERIPH_CLOCK

static volatile bool s_emitter_busy = false;

void coba_emitter_init(void) {
    gpio_init_type gpio_init_struct;

    crm_periph_clock_enable(TX1_GPIO_CRM, TRUE);
    crm_periph_clock_enable(TX2_GPIO_CRM, TRUE);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;
    gpio_init_struct.gpio_mode           = GPIO_MODE_OUTPUT;

    /* Инициализация PE11 */
    gpio_init_struct.gpio_pins = TX1_GPIO_PIN;
    gpio_init(TX1_GPIO_PORT, &gpio_init_struct);
    gpio_bits_reset(TX1_GPIO_PORT, TX1_GPIO_PIN);

    /* Инициализация PF13 */
    gpio_init_struct.gpio_pins = TX2_GPIO_PIN;
    gpio_init(TX2_GPIO_PORT, &gpio_init_struct);
    gpio_bits_reset(TX2_GPIO_PORT, TX2_GPIO_PIN);

    s_emitter_busy = false;
}

void coba_emitter_trigger(coba_emitter_id_t emitter) {
    s_emitter_busy = true;

    /*
     * Генерация пачки из 6 импульсов частотой 40 кГц (период 25 мкс, полупериод 12.5 мкс).
     * Для точности тактирования на Cortex-M4F (частота ядра до 288 МГц) используется
     * прецизионный цикл задержки с калиброванным счетчиком тактов.
     */
    const uint32_t half_period_ticks = (system_core_clock / COBA_ULTRASONIC_FREQ_HZ) / 2U;
    gpio_type *port = (emitter == COBA_EMITTER_1) ? TX1_GPIO_PORT : TX2_GPIO_PORT;
    uint16_t pin       = (emitter == COBA_EMITTER_1) ? TX1_GPIO_PIN  : TX2_GPIO_PIN;

    for (uint32_t pulse = 0; pulse < COBA_BURST_PULSE_COUNT; pulse++) {
        gpio_bits_set(port, pin);
        uint32_t t_start = DWT->CYCCNT;
        while ((DWT->CYCCNT - t_start) < half_period_ticks) {
            __NOP();
        }

        gpio_bits_reset(port, pin);
        t_start = DWT->CYCCNT;
        while ((DWT->CYCCNT - t_start) < half_period_ticks) {
            __NOP();
        }
    }

    s_emitter_busy = false;
}

bool coba_emitter_is_busy(void) {
    return s_emitter_busy;
}