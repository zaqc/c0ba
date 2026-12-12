#include "coba_dsp.h"
#include <math.h>

/* Коэффициенты 2-го порядка полосового БИХ-фильтра (Fc = 40 кГц, Fs = 1 МГц, Q ~ 4) */
static const float s_bpf_b0 =  0.03046f;
static const float s_bpf_b1 =  0.00000f;
static const float s_bpf_b2 = -0.03046f;
static const float s_bpf_a1 = -1.87520f;
static const float s_bpf_a2 =  0.93908f;

void coba_dsp_bandpass_filter(const int16_t *input, float *output, uint32_t length) {
    float x1 = 0.0f, x2 = 0.0f;
    float y1 = 0.0f, y2 = 0.0f;

    for (uint32_t i = 0; i < length; i++) {
        float x0 = (float)input[i];
        float y0 = s_bpf_b0 * x0 + s_bpf_b1 * x1 + s_bpf_b2 * x2 - s_bpf_a1 * y1 - s_bpf_a2 * y2;

        output[i] = y0;
        x2 = x1;
        x1 = x0;
        y2 = y1;
        y1 = y0;
    }
}

void coba_dsp_extract_envelope(const float *signal, float *envelope, uint32_t length) {
    /*
     * Квадратурная демодуляция 40 кГц при Fs = 1 МГц (период = 25 отсчетов, фазовый сдвиг pi/2 = 6.25 отсчетов ~ 6 отсчетов)
     * Огибающая: Env[i] = sqrt(x[i]^2 + x[i - 6]^2)
     */
    const uint32_t quarter_period = 6U;

    for (uint32_t i = 0; i < quarter_period && i < length; i++) {
        envelope[i] = fabsf(signal[i]);
    }

    for (uint32_t i = quarter_period; i < length; i++) {
        float i_comp = signal[i];
        float q_comp = signal[i - quarter_period];
        envelope[i] = sqrtf(i_comp * i_comp + q_comp * q_comp);
    }
}

void coba_dsp_estimate_tof(const float *signal,
                           const float *envelope,
                           uint32_t length,
                           float sound_speed,
                           float hw_delay,
                           coba_tof_result_t *result) {
    result->is_valid = false;
    result->tof_seconds = 0.0f;
    result->distance_meters = 0.0f;
    result->peak_amplitude = 0.0f;

    if (length < 100U) {
        return;
    }

    /* Оценка уровня шума в начальной зоне (до 150 отсчетов) */
    float noise_sum = 0.0f;
    const uint32_t noise_window = 150U;
    for (uint32_t i = 0; i < noise_window; i++) {
        noise_sum += envelope[i];
    }
    float noise_floor = noise_sum / (float)noise_window;

    /* Поиск абсолютного пика огибающей */
    float max_peak = 0.0f;
    uint32_t max_idx = 0;
    for (uint32_t i = noise_window; i < length; i++) {
        if (envelope[i] > max_peak) {
            max_peak = envelope[i];
            max_idx = i;
        }
    }

    result->peak_amplitude = max_peak;

    /* Проверка минимального соотношения сигнал/шум */
    if (noise_floor < 1.0f) {
        noise_floor = 1.0f;
    }
    float snr = 20.0f * log10f(max_peak / noise_floor);
    result->snr_db = snr;

    if (snr < 12.0f || max_peak < 80.0f) {
        return; /* Сигнал за пределами достоверного порога */
    }

    /* Порог переднего фронта огибающей (например, 25% от максимума) */
    float threshold = max_peak * 0.25f;
    uint32_t front_idx = 0;

    for (uint32_t i = noise_window; i < max_idx; i++) {
        if (envelope[i] >= threshold) {
            front_idx = i;
            break;
        }
    }

    if (front_idx == 0) {
        return;
    }

    /* Субдискретный поиск ближайшего перехода через ноль радиосигнала */
    float sub_sample_idx = (float)front_idx;
    for (uint32_t i = (front_idx > 10 ? front_idx - 10 : 0); i < front_idx + 10 && i < (length - 1); i++) {
        if ((signal[i] <= 0.0f && signal[i + 1] > 0.0f) || (signal[i] >= 0.0f && signal[i + 1] < 0.0f)) {
            /* Линейная интерполяция точки нуля */
            float frac = -signal[i] / (signal[i + 1] - signal[i]);
            sub_sample_idx = (float)i + frac;
            break;
        }
    }

    /* Расчет времени (секунды) с компенсацией аппаратной задержки */
    float tof_us = (sub_sample_idx / (float)COBA_ADC_SAMPLE_RATE_HZ) * 1000000.0f - hw_delay;
    if (tof_us < 0.0f) {
        tof_us = 0.0f;
    }

    result->tof_seconds = tof_us * 1.0e-6f;
    result->distance_meters = result->tof_seconds * sound_speed;
    result->is_valid = true;
}