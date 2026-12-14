#include "coba_dsp.h"
#include <math.h>
#include <string.h>

/*
 * Коэффициенты 2-го порядка полосового БИХ-фильтра:
 * Fc = 40.0 кГц, Fs = 833.333 кГц (25 МГц / 30 тактов), Q = 2.0
 */
static const float s_bpf_b0 =  0.069128f;
static const float s_bpf_b1 =  0.000000f;
static const float s_bpf_b2 = -0.069128f;
static const float s_bpf_a1 = -1.777709f;
static const float s_bpf_a2 =  0.861743f;

void coba_dsp_config_default(coba_dsp_config_t *cfg) {
    if (!cfg) return;
    cfg->sound_speed_m_s    = 343.0f;
    cfg->hardware_delay_us  = 24.5f;
    cfg->blind_zone_us      = 350.0f; /* 350 мкс отсекает наводку импульса излучения (~120 мм) */
    cfg->tgc_enable         = true;   /* ВРЧ активна */
    cfg->tgc_slope_db_ms    = 3.0f;   /* Наклон компенсации 3.0 дБ на миллисекунду */
    cfg->threshold_ratio    = 0.50f;  /* Порог 50% от максимума пачки — самый устойчивый */
    cfg->method             = COBA_DSP_METHOD_THRESHOLD; /* По умолчанию адаптивный порог 50% */
    cfg->envelope_type      = COBA_ENVELOPE_RECTIFIED_SMOOTH; /* Выпрямление + 2-этапное сглаживание */
    cfg->rect_smooth_window = 11U;    /* Окно сглаживания 11 точек (полный полупериод 40 кГц) */
    cfg->zero_cross_snap    = false;  /* Плавная интерполяция по огибающей без перескока периодов */
}

void coba_dsp_bandpass_filter(const float *input, float *output, uint32_t length) {
    float x1 = 0.0f, x2 = 0.0f;
    float y1 = 0.0f, y2 = 0.0f;

    for (uint32_t i = 0; i < length; i++) {
        float x0 = input[i];
        float y0 = s_bpf_b0 * x0 + s_bpf_b1 * x1 + s_bpf_b2 * x2 - s_bpf_a1 * y1 - s_bpf_a2 * y2;

        output[i] = y0;
        x2 = x1;
        x1 = x0;
        y2 = y1;
        y1 = y0;
    }
}

void coba_dsp_apply_tgc(float *signal, uint32_t length, float blind_zone_us, float slope_db_ms) {
    if (slope_db_ms <= 0.0f) {
        return;
    }

    uint32_t blind_samples = (uint32_t)((blind_zone_us * (float)COBA_DSP_SAMPLE_RATE_HZ) / 1000000.0f);
    if (blind_samples >= length) {
        return;
    }

    const float max_gain = 15.8f; /* ограничение 24 дБ */

    for (uint32_t i = blind_samples; i < length; i++) {
        float t_ms = (float)(i - blind_samples) * (COBA_DSP_SAMPLE_PERIOD_US * 0.001f);
        float gain_db = slope_db_ms * t_ms;
        float gain = powf(10.0f, gain_db * 0.05f);
        if (gain > max_gain) {
            gain = max_gain;
        }
        signal[i] *= gain;
    }
}

void coba_dsp_extract_rectified_envelope(const float *signal, float *envelope, uint32_t length, uint32_t smooth_win) {
    if (length == 0) return;
    if (smooth_win < 3) smooth_win = 3;
    if (smooth_win > 31) smooth_win = 31;
    if ((smooth_win % 2) == 0) smooth_win++;

    int half_win = (int)(smooth_win / 2);

    /* Шаг 1: Двухполупериодное выпрямление */
    static float s_rect[COBA_DSP_SAMPLES_COUNT];
    for (uint32_t i = 0; i < length; i++) {
        s_rect[i] = fabsf(signal[i]);
    }

    /* Шаг 2: Легкое первичное сглаживание скользящим окном 5 точек */
    static float s_temp[COBA_DSP_SAMPLES_COUNT];
    const int h5 = 2;
    for (int i = 0; i < (int)length; i++) {
        float val_sum = 0.0f;
        int count = 0;
        for (int k = -h5; k <= h5; k++) {
            int idx = i + k;
            if (idx >= 0 && idx < (int)length) {
                val_sum += s_rect[idx];
                count++;
            }
        }
        s_temp[i] = (count > 0) ? (val_sum / (float)count) : s_rect[i];
    }

    /* Шаг 3: Построение огибающей сглаживающим окном smooth_win */
    for (int i = 0; i < (int)length; i++) {
        float val_sum = 0.0f;
        int count = 0;
        for (int k = -half_win; k <= half_win; k++) {
            int idx = i + k;
            if (idx >= 0 && idx < (int)length) {
                val_sum += s_temp[idx];
                count++;
            }
        }
        envelope[i] = (count > 0) ? (val_sum / (float)count) : s_temp[i];
    }
}

void coba_dsp_extract_envelope(const float *signal, float *envelope, uint32_t length) {
    const uint32_t quarter_period = 5U;

    for (uint32_t i = 0; i < quarter_period && i < length; i++) {
        envelope[i] = fabsf(signal[i]);
    }

    for (uint32_t i = quarter_period; i < length; i++) {
        float i_comp = signal[i];
        float q_comp = signal[i - quarter_period];
        envelope[i] = sqrtf(i_comp * i_comp + q_comp * q_comp);
    }
}

void coba_dsp_smooth_envelope(float *envelope, uint32_t length) {
    if (length < 10) return;
    float prev2 = envelope[0];
    float prev1 = envelope[1];

    for (uint32_t i = 2; i < length - 2; i++) {
        float cur = envelope[i];
        envelope[i] = (prev2 + prev1 + cur + envelope[i + 1] + envelope[i + 2]) * 0.2f;
        prev2 = prev1;
        prev1 = cur;
    }
}

void coba_dsp_estimate_tof(const float *signal,
                           const float *envelope,
                           uint32_t length,
                           const coba_dsp_config_t *cfg,
                           coba_tof_result_t *result) {
    memset(result, 0, sizeof(coba_tof_result_t));
    result->is_valid = false;

    if (length < 300U || !cfg) {
        return;
    }

    /* 1. Граница мёртвой зоны бланкирования наводки */
    uint32_t blind_samples = (uint32_t)((cfg->blind_zone_us * (float)COBA_DSP_SAMPLE_RATE_HZ) / 1000000.0f);
    if (blind_samples < 50U) {
        blind_samples = 50U;
    }
    if (blind_samples >= (length - 150U)) {
        blind_samples = length - 150U;
    }

    /* 2. Оценка фонового шума */
    uint32_t noise_len = 100U;
    float noise_sum = 0.0f;
    for (uint32_t i = blind_samples; i < (blind_samples + noise_len); i++) {
        noise_sum += envelope[i];
    }
    float noise_floor = noise_sum / (float)noise_len;
    if (noise_floor < 1.0f) {
        noise_floor = 1.0f;
    }
    result->noise_floor = noise_floor;

    /* 3. Поиск глобального пика пачки за пределами мертвой зоны */
    float max_peak = 0.0f;
    uint32_t max_idx = blind_samples;
    for (uint32_t i = blind_samples; i < length; i++) {
        if (envelope[i] > max_peak) {
            max_peak = envelope[i];
            max_idx = i;
        }
    }

    result->peak_amplitude = max_peak;
    result->peak_index = max_idx;

    /* 4. Расчет SNR */
    float snr = 20.0f * log10f(max_peak / noise_floor);
    result->snr_db = snr;

    if (snr < 7.0f || max_peak < 20.0f || max_idx <= (blind_samples + 10U)) {
        return;
    }

    /* 5. Адаптивный порог */
    float ratio = cfg->threshold_ratio;
    if (ratio < 0.05f) ratio = 0.05f;
    if (ratio > 0.85f) ratio = 0.85f;

    float threshold = max_peak * ratio;
    if (threshold < (noise_floor * 2.2f)) {
        threshold = noise_floor * 2.2f;
    }
    result->threshold_level = threshold;

    /* 6. Вычисление момента прихода ToF */

    /* ========================================================================
     * МЕТОД 0 (По умолчанию): Адаптивный порог (50%) с плавной интерполяцией
     * ======================================================================== */
    if (cfg->method == COBA_DSP_METHOD_THRESHOLD) {
        uint32_t front_idx = blind_samples;
        for (uint32_t i = blind_samples; i < max_idx; i++) {
            if (envelope[i] >= threshold) {
                front_idx = i;
                break;
            }
        }
        result->front_index = front_idx;

        if (cfg->zero_cross_snap) {
            /* Опциональная привязка к переходу нуля радиосигнала */
            float sub_sample = (float)front_idx;
            uint32_t s_start = (front_idx > 12) ? (front_idx - 12) : blind_samples;
            uint32_t s_end   = (front_idx + 12 < length - 1) ? (front_idx + 12) : (length - 1);

            for (uint32_t i = s_start; i < s_end; i++) {
                if (signal[i] <= 0.0f && signal[i + 1] > 0.0f) {
                    float denom = signal[i + 1] - signal[i];
                    if (fabsf(denom) > 1.0e-5f) {
                        float frac = -signal[i] / denom;
                        sub_sample = (float)i + frac;
                        break;
                    }
                }
            }
            result->sub_sample_index = sub_sample;
        } else {
            /* Плавная непрерывная субдискретная интерполяция непосредственно по огибающей */
            if (front_idx > blind_samples && front_idx < length) {
                float y0 = envelope[front_idx - 1];
                float y1 = envelope[front_idx];
                float dy = y1 - y0;
                if (fabsf(dy) > 1.0e-5f) {
                    float frac = (threshold - y0) / dy;
                    if (frac < 0.0f) frac = 0.0f;
                    if (frac > 1.0f) frac = 1.0f;
                    result->sub_sample_index = (float)(front_idx - 1) + frac;
                } else {
                    result->sub_sample_index = (float)front_idx;
                }
            } else {
                result->sub_sample_index = (float)front_idx;
            }
        }
    }
    /* ========================================================================
     * МЕТОД 1: МНК-экстраполяция угла нарастания фронта к уровню шума
     * ======================================================================== */
    else if (cfg->method == COBA_DSP_METHOD_SLOPE_EXTRAPOLATION) {
        float y_low  = max_peak * 0.20f;
        float y_high = max_peak * 0.60f;
        if (y_low < (noise_floor * 2.0f)) y_low = noise_floor * 2.0f;

        uint32_t n_low = 0;
        uint32_t n_high = 0;

        for (uint32_t i = blind_samples; i < max_idx; i++) {
            if (n_low == 0 && envelope[i] >= y_low) {
                n_low = i;
            }
            if (envelope[i] >= y_high) {
                n_high = i;
                break;
            }
        }

        if (n_low > 0 && n_high > n_low && (n_high - n_low) >= 3U) {
            float S_x = 0.0f, S_y = 0.0f, S_xx = 0.0f, S_xy = 0.0f;
            uint32_t N_pts = 0;

            for (uint32_t i = n_low; i <= n_high; i++) {
                float x = (float)i;
                float y = envelope[i];
                S_x += x;
                S_y += y;
                S_xx += x * x;
                S_xy += x * y;
                N_pts++;
            }

            float delta = (float)N_pts * S_xx - S_x * S_x;
            if (fabsf(delta) > 1.0e-5f) {
                float k = ((float)N_pts * S_xy - S_x * S_y) / delta;
                float b = (S_xx * S_y - S_x * S_xy) / delta;

                result->slope_k = k;
                result->intercept_b = b;
                result->fit_x_start = (float)n_low;
                result->fit_x_end   = (float)n_high;

                if (k > 0.05f) {
                    float x_intercept = (noise_floor - b) / k;
                    if (x_intercept < (float)blind_samples) {
                        x_intercept = (float)blind_samples;
                    }
                    if (x_intercept > (float)n_low) {
                        x_intercept = (float)n_low;
                    }

                    result->sub_sample_index = x_intercept;
                    result->front_index = (uint32_t)x_intercept;
                }
            }
        }

        if (result->sub_sample_index == 0.0f) {
            uint32_t front_idx = blind_samples;
            for (uint32_t i = blind_samples; i < max_idx; i++) {
                if (envelope[i] >= threshold) {
                    front_idx = i;
                    break;
                }
            }
            result->front_index = front_idx;
            result->sub_sample_index = (float)front_idx;
        }
    }
    /* ========================================================================
     * МЕТОД 2: Двухпороговый метод с обратным шагом от 50%+
     * ======================================================================== */
    else if (cfg->method == COBA_DSP_METHOD_DUAL_TRACK_BACK) {
        uint32_t high_idx = blind_samples;
        for (uint32_t i = blind_samples; i < max_idx; i++) {
            if (envelope[i] >= threshold) {
                high_idx = i;
                break;
            }
        }

        float low_threshold = max_peak * 0.15f;
        if (low_threshold < (noise_floor * 2.0f)) {
            low_threshold = noise_floor * 2.0f;
        }

        uint32_t backtrack_idx = high_idx;
        while (backtrack_idx > blind_samples && envelope[backtrack_idx] > low_threshold) {
            backtrack_idx--;
        }

        result->front_index = backtrack_idx;
        result->sub_sample_index = (float)backtrack_idx;
    }
    /* ========================================================================
     * МЕТОД 3: Точка максимальной крутизны фронта
     * ======================================================================== */
    else if (cfg->method == COBA_DSP_METHOD_MAX_SLOPE) {
        float max_slope = 0.0f;
        uint32_t slope_idx = blind_samples;

        for (uint32_t i = blind_samples + 2U; i < max_idx; i++) {
            float slope = envelope[i] - envelope[i - 2U];
            if (slope > max_slope) {
                max_slope = slope;
                slope_idx = i;
            }
        }

        result->front_index = slope_idx;
        result->sub_sample_index = (float)slope_idx;
    }
    /* ========================================================================
     * МЕТОД 4: Энергетический центр тяжести пачки
     * ======================================================================== */
    else {
        float sum_e = 0.0f;
        float sum_te = 0.0f;
        uint32_t c_start = (max_idx > 40) ? (max_idx - 40) : blind_samples;
        uint32_t c_end   = (max_idx + 40 < length) ? (max_idx + 40) : length;

        for (uint32_t i = c_start; i < c_end; i++) {
            float e = envelope[i] * envelope[i];
            sum_e += e;
            sum_te += (float)i * e;
        }

        float detected = (float)max_idx;
        if (sum_e > 1.0e-3f) {
            detected = (sum_te / sum_e) - 52.0f;
            if (detected < (float)blind_samples) detected = (float)blind_samples;
        }
        result->front_index = (uint32_t)detected;
        result->sub_sample_index = detected;
    }

    /* 7. Точный расчет времени ToF и дистанции */
    float raw_time_us = (result->sub_sample_index / (float)COBA_DSP_SAMPLE_RATE_HZ) * 1000000.0f;
    result->raw_front_time_us = raw_time_us;

    float tof_us = raw_time_us - cfg->hardware_delay_us;
    if (tof_us < 0.0f) {
        tof_us = 0.0f;
    }
    result->tof_microseconds = tof_us;
    result->tof_seconds = tof_us * 1.0e-6f;

    result->distance_mm = result->tof_seconds * cfg->sound_speed_m_s * 1000.0f;
    result->is_valid = true;
}

void coba_dsp_process_channel(const float *raw_signal_samples,
                              float *filtered_out,
                              float *envelope_out,
                              uint32_t length,
                              const coba_dsp_config_t *cfg,
                              coba_tof_result_t *result) {
    coba_dsp_bandpass_filter(raw_signal_samples, filtered_out, length);
    if (cfg && cfg->tgc_enable) {
        coba_dsp_apply_tgc(filtered_out, length, cfg->blind_zone_us, cfg->tgc_slope_db_ms);
    }
    if (cfg && cfg->envelope_type == COBA_ENVELOPE_RECTIFIED_SMOOTH) {
        coba_dsp_extract_rectified_envelope(filtered_out, envelope_out, length, cfg->rect_smooth_window);
    } else {
        coba_dsp_extract_envelope(filtered_out, envelope_out, length);
        coba_dsp_smooth_envelope(envelope_out, length);
    }
    coba_dsp_estimate_tof(filtered_out, envelope_out, length, cfg, result);
}