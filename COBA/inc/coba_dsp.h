#ifndef COBA_DSP_H
#define COBA_DSP_H

#include <stdint.h>
#include <stdbool.h>
#include "coba_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float tof_seconds;     /* Рассчитанное время пролета луча */
    float distance_meters; /* Дистанция в метрах */
    float peak_amplitude;  /* Максимальная амплитуда огибающей */
    float snr_db;          /* Соотношение сигнал/шум */
    bool  is_valid;        /* Валидность детектированного эхо-сигнала */
} coba_tof_result_t;

/**
 * @brief Полосовая IIR фильтрация массива отсчетов вокруг 40 кГц
 */
void coba_dsp_bandpass_filter(const int16_t *input, float *output, uint32_t length);

/**
 * @brief Вычисление огибающей сигнала квадратурным методом
 */
void coba_dsp_extract_envelope(const float *signal, float *envelope, uint32_t length);

/**
 * @brief Вычисление ToF по первому порогу и переходу через ноль для субмикросекундной точности
 * @param signal Отфильтрованный сигнал
 * @param envelope Огибающая сигнала
 * @param length Количество отсчетов
 * @param sound_speed Скорость звука в среде
 * @param hw_delay Задержка аппаратного тракта (мкс)
 * @param result Результат расчета ToF
 */
void coba_dsp_estimate_tof(const float *signal,
                           const float *envelope,
                           uint32_t length,
                           float sound_speed,
                           float hw_delay,
                           coba_tof_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* COBA_DSP_H */