#ifndef COBA_RECEIVER_H
#define COBA_RECEIVER_H

#include "at32f435_437.h"
#include "coba_config.h"
#include "coba_emitter.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Структура буферов оцифровки:
 * Для каждого из двух излучений (T1 и T2) оцифровываются 4 канала.
 * ADC1 оцифровывает PA0 (R0) и PC0 (R1) чередуя: [R0, R1, R0, R1, ...]
 * ADC2 оцифровывает PC2 (R2) и PC3 (R3) чередуя: [R2, R3, R2, R3, ...]
 */
#define COBA_ADC_DMA_BUFFER_SIZE  (COBA_SAMPLES_PER_CHANNEL * 2U)

typedef struct {
    uint16_t adc1_raw[COBA_ADC_DMA_BUFFER_SIZE];
    uint16_t adc2_raw[COBA_ADC_DMA_BUFFER_SIZE];
} coba_raw_burst_data_t;

typedef struct {
    coba_raw_burst_data_t t1_data;
    coba_raw_burst_data_t t2_data;
    volatile bool         t1_ready;
    volatile bool         t2_ready;
} coba_acquisition_context_t;

/**
 * @brief Инициализация периферии АЦП (ADC1, ADC2), каналов DMA и DMAMUX
 */
void coba_receiver_init(void);

/**
 * @brief Подготовка и армирование DMA для оцифровки пачки
 * @param emitter_stage Выбор текущей фазы излучения (COBA_EMITTER_1 или COBA_EMITTER_2)
 */
void coba_receiver_arm(coba_emitter_id_t emitter_stage);

/**
 * @brief Запуск синхронной конверсии АЦП
 */
void coba_receiver_start_conversion(void);

/**
 * @brief Проверка готовности кадра оцифровки
 */
bool coba_receiver_is_completed(coba_emitter_id_t emitter_stage);

/**
 * @brief Проверка наличия полностью готовых данных от АЦП для заданной фазы
 */
bool coba_receiver_has_data(coba_emitter_id_t emitter_stage);

/**
 * @brief Принудительная остановка и сброс DMA/АЦП при таймауте
 */
void coba_receiver_abort(coba_emitter_id_t emitter_stage);

/**
 * @brief Получение указателя на деинтерливированный массив отсчетов конкретного приемника
 * @param emitter_stage Фаза T1 или T2
 * @param rx_index Индекс приемника (0..3)
 * @param out_samples Буфер назначения размером не менее COBA_SAMPLES_PER_CHANNEL
 */
void coba_receiver_extract_channel(coba_emitter_id_t emitter_stage,
                                   uint8_t rx_index,
                                   int16_t *out_samples);

#ifdef __cplusplus
}
#endif

#endif /* COBA_RECEIVER_H */