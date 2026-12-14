#ifndef COBA_DSP_H
#define COBA_DSP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Аппаратная частота дискретизации АЦП (25 МГц / 30 тактов = 833 333 Гц) */
#define COBA_DSP_SAMPLE_RATE_HZ     833333U
#define COBA_DSP_SAMPLE_PERIOD_US   1.200f

/* Длина буфера оцифровки одного канала */
#define COBA_DSP_SAMPLES_COUNT      5000U

/**
 * @brief Методы определения момента прихода ToF
 */
typedef enum {
    COBA_DSP_METHOD_THRESHOLD           = 0, /* Адаптивный порог огибающей (Рекомендуемый, 50%) */
    COBA_DSP_METHOD_SLOPE_EXTRAPOLATION = 1, /* МНК-экстраполяция угла нарастания фронта к нулю */
    COBA_DSP_METHOD_DUAL_TRACK_BACK     = 2, /* Двухпороговый метод с обратным шагом от 50% */
    COBA_DSP_METHOD_MAX_SLOPE           = 3, /* Точка максимальной крутизны фронта */
    COBA_DSP_METHOD_CENTROID            = 4  /* Энергетический центр тяжести пачки */
} coba_dsp_method_t;

/**
 * @brief Способ построения огибающей
 */
typedef enum {
    COBA_ENVELOPE_RECTIFIED_SMOOTH      = 0, /* Выпрямление (|x|) + 2-этапное сглаживание ФНЧ */
    COBA_ENVELOPE_QUADRATURE            = 1  /* Квадратурная демодуляция (I/Q, сдвиг pi/2) */
} coba_envelope_type_t;

/**
 * @brief Конфигурация параметров ЦОС
 */
typedef struct {
    float                 sound_speed_m_s;    /* Скорость звука (м/с) */
    float                 hardware_delay_us;  /* Аппаратная задержка фильтров и тракта (мкс) */
    float                 blind_zone_us;      /* Мёртвая зона бланкирования наводки излучателя (мкс) */
    bool                  tgc_enable;         /* Включение временной регулировки чувствительности (ВРЧ) */
    float                 tgc_slope_db_ms;    /* Крутизна усиления ВРЧ (дБ/мс) */
    float                 threshold_ratio;    /* Порог срабатывания от пика (например, 0.50f = 50%) */
    coba_dsp_method_t     method;             /* Метод детектирования фронта */
    coba_envelope_type_t  envelope_type;      /* Тип построения огибающей */
    uint32_t              rect_smooth_window; /* Окно сглаживания выпрямленного сигнала (отсчетов) */
    bool                  zero_cross_snap;    /* Привязка к переходу нуля (true) или гладкая интерполяция (false) */
} coba_dsp_config_t;

/**
 * @brief Структура с подробными результатами ЦОС и ToF
 */
typedef struct {
    float    tof_seconds;       /* Время пролета (секунды) */
    float    tof_microseconds;  /* Время пролета (микросекунды) с компенсацией задержки */
    float    distance_mm;       /* Рассчитанная дистанция (мм) */
    float    peak_amplitude;    /* Максимальная амплитуда огибающей (LSB) */
    uint32_t peak_index;        /* Индекс максимального отсчета */
    float    noise_floor;       /* Средний уровень шума (LSB) */
    float    snr_db;            /* Соотношение сигнал/шум (дБ) */
    float    threshold_level;   /* Уровень порога обнаружения фронта (LSB) */
    uint32_t front_index;       /* Индекс детектированного фронта */
    float    sub_sample_index;  /* Субдискретный индекс нуля / огибающей */
    float    raw_front_time_us; /* Время фронта без вычета аппаратной задержки (мкс) */

    float    slope_k;           /* Наклон линии фронта (LSB / отсчёт) */
    float    intercept_b;       /* Смещение линии фронта */
    float    fit_x_start;       /* Начало участка аппроксимации (отсчет) */
    float    fit_x_end;         /* Конец участка аппроксимации (отсчет) */

    bool     is_valid;          /* Флаг успешного детектирования эхо-сигнала */
} coba_tof_result_t;

/**
 * @brief Получение конфигурации ЦОС по умолчанию
 */
void coba_dsp_config_default(coba_dsp_config_t *cfg);

/**
 * @brief Полосовой IIR фильтр 2-го порядка (40 кГц, Q=2.0)
 */
void coba_dsp_bandpass_filter(const float *input, float *output, uint32_t length);

/**
 * @brief Применение временной регулировки чувствительности (ВРЧ / TGC)
 */
void coba_dsp_apply_tgc(float *signal, uint32_t length, float blind_zone_us, float slope_db_ms);

/**
 * @brief Вычисление огибающей методом выпрямления (|x|) с 2-этапным сглаживанием
 */
void coba_dsp_extract_rectified_envelope(const float *signal, float *envelope, uint32_t length, uint32_t smooth_win);

/**
 * @brief Вычисление огибающей квадратурным методом (сдвиг pi/2 = 5 отсчетов)
 */
void coba_dsp_extract_envelope(const float *signal, float *envelope, uint32_t length);

/**
 * @brief Сглаживание микропульсаций огибающей (фильтр скользящего среднего 5 точек)
 */
void coba_dsp_smooth_envelope(float *envelope, uint32_t length);

/**
 * @brief Определение момента прихода (ToF) с защитой от наводки и джиттера
 */
void coba_dsp_estimate_tof(const float *signal,
                           const float *envelope,
                           uint32_t length,
                           const coba_dsp_config_t *cfg,
                           coba_tof_result_t *result);

/**
 * @brief Комплексная обработка сырого сигнала "из конца в конец"
 */
void coba_dsp_process_channel(const float *raw_signal_samples,
                              float *filtered_out,
                              float *envelope_out,
                              uint32_t length,
                              const coba_dsp_config_t *cfg,
                              coba_tof_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* COBA_DSP_H */