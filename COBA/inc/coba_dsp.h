#ifndef COBA_DSP_H
#define COBA_DSP_H

#include <stdint.h>
#include <stdbool.h>
#include "coba_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COBA_DSP_SAMPLE_RATE_HZ     833333U
#define COBA_DSP_SAMPLE_PERIOD_US   1.200f
#define COBA_DSP_SAMPLES_COUNT      COBA_SAMPLES_PER_CHANNEL

typedef enum {
    COBA_DSP_METHOD_THRESHOLD           = 0,
    COBA_DSP_METHOD_SLOPE_EXTRAPOLATION = 1,
    COBA_DSP_METHOD_DUAL_TRACK_BACK     = 2,
    COBA_DSP_METHOD_MAX_SLOPE           = 3,
    COBA_DSP_METHOD_CENTROID            = 4
} coba_dsp_method_t;

typedef enum {
    COBA_ENVELOPE_RECTIFIED_SMOOTH      = 0,
    COBA_ENVELOPE_QUADRATURE            = 1
} coba_envelope_type_t;

typedef struct {
    float                 sound_speed_m_s;
    float                 hardware_delay_us;
    float                 blind_zone_us;
    bool                  tgc_enable;
    float                 tgc_slope_db_ms;
    float                 threshold_ratio;
    coba_dsp_method_t     method;
    coba_envelope_type_t  envelope_type;
    uint32_t              rect_smooth_window;
    bool                  zero_cross_snap;
} coba_dsp_config_t;

typedef struct {
    float    tof_seconds;
    float    tof_microseconds;
    float    distance_mm;
    float    peak_amplitude;
    uint32_t peak_index;
    float    noise_floor;
    float    snr_db;
    float    threshold_level;
    uint32_t front_index;
    float    sub_sample_index;
    float    raw_front_time_us;
    float    slope_k;
    float    intercept_b;
    float    fit_x_start;
    float    fit_x_end;
    bool     is_valid;
} coba_tof_result_t;

void coba_dsp_config_default(coba_dsp_config_t *cfg);
void coba_dsp_bandpass_filter(const float *input, float *output, uint32_t length);
void coba_dsp_apply_tgc(float *signal, uint32_t length, float blind_zone_us, float slope_db_ms);
void coba_dsp_extract_rectified_envelope(const float *signal, float *envelope, uint32_t length, uint32_t smooth_win);
void coba_dsp_extract_envelope(const float *signal, float *envelope, uint32_t length);
void coba_dsp_smooth_envelope(float *envelope, uint32_t length);

void coba_dsp_estimate_tof(const float *signal,
                           const float *envelope,
                           uint32_t length,
                           const coba_dsp_config_t *cfg,
                           coba_tof_result_t *result);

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