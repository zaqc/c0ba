#ifndef COBA_CONFIG_H
#define COBA_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "coba_eth_bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Частота генерации ультразвука излучателей (Гц) */
#define COBA_ULTRASONIC_FREQ_HZ         40000U
/* Количество периодов в излучаемой пачке */
#define COBA_BURST_PULSE_COUNT          6U

/*
 * Аппаратная частота дискретизации одного канала АЦП (Гц):
 * ADC Clock = 25.000 МГц (HCLK 250 МГц / 10).
 * Преобразование 1 канала = 2.5 (sampling) + 12.5 (conv) = 15 тактов (600 нс).
 * Пара каналов регулярной группы = 30 тактов = 1.200 мкс.
 * Fs = 25 000 000 / 30 = 833 333 Гц (период 1.200 мкс).
 */
#define COBA_ADC_SAMPLE_RATE_HZ         833333U

/* Длительность окна оцифровки: 5000 отсчетов * 1.2 мкс = 6000 мкс (6.0 мс) */
#define COBA_ACQ_WINDOW_US              6000U
/* Количество отсчетов на один канал за окно оцифровки */
#define COBA_SAMPLES_PER_CHANNEL        5000U

/* Общее число приемников и излучателей */
#define COBA_RX_CHANNELS_NUM            4U
#define COBA_TX_EMITTERS_NUM            2U

/* Номинальная скорость звука при 0 C в сухом воздухе (м/с) */
#define COBA_SPEED_OF_SOUND_0C          331.3f
/* Аппаратно-зависимая задержка фильтров и пьезоэлементов (мкс) */
#define COBA_HARDWARE_DELAY_US          24.5f

/* Геометрические параметры базовой калиброванной рамки на рельсе (в миллиметрах) */
#define COBA_RECEIVER_FRAME_WIDTH_MM    120.0f
#define COBA_RECEIVER_FRAME_HEIGHT_MM   200.0f

/* Калиброванное расстояние между излучателями T1 и T2 на корпусе ПЭП (мм) */
#define COBA_BASE_DISTANCE_MM           35.0f
/* Допустимая невязка длины базы между T1 и T2 для валидации кадра (мм) */
#define COBA_BASE_TOLERANCE_MARGIN_MM   2.5f

/* 2D-координата */
typedef struct {
    float x;
    float y;
} coba_point2d_t;

/* Конфигурация калиброванной геометрии системы */
typedef struct {
    coba_point2d_t rx_pos[COBA_RX_CHANNELS_NUM]; /* Позиции приемников R0, R1, R2, R3 */
    float base_distance_mm;                      /* Расстояние T1 - T2 */
    float tolerance_margin_mm;                   /* Допуск на валидацию базы */
    float temperature_celsius;                   /* Температура среды для термокомпенсации */
    float sound_velocity_m_s;                    /* Текущая расчетная скорость звука */
    float hardware_delay_us;                     /* Задержка тракта */
} coba_system_config_t;

/* Глобальная функция расчета скорости звука от температуры */
static inline float coba_calc_sound_speed(float temp_celsius) {
    if (temp_celsius < -50.0f) {
        temp_celsius = -50.0f;
    }
    return COBA_SPEED_OF_SOUND_0C * 0.606f * (float)(temp_celsius + 273.15f) / 16.527f;
}

#ifdef __cplusplus
}
#endif

#endif /* COBA_CONFIG_H */