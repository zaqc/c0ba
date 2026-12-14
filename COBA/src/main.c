/**
 * @file main.c
 * @brief Главный модуль системы акустического позиционирования УЗ датчика (C0BA)
 * @details Реализует конечный автомат циклов зондирования TDMA (40 Гц),
 *          сбор данных по DMA с двух АЦП (ADC1/ADC2), цифровую обработку
 *          сигналов ToF с защитой от наводок и ВРЧ (TGC),
 *          трилатерацию положения излучателей T1/T2,
 *          проверку калиброванной базы, передачу телеметрии и сырых отсчетов по Ethernet UDP,
 *          а также прием UDP настроек и ARP.
 * Target MCU: Artery AT32F437ZMT7 (ARM Cortex-M4F, 288 MHz)
 * Library:    AT32F435_437_Firmware_Library_EN_V2.1.0 (2022-08-16)
 */

#include "at32f435_437.h"
#include "at32f435_437_clock.h"
#include "coba_config.h"
#include "coba_emitter.h"
#include "coba_receiver.h"
#include "coba_dsp.h"
#include "coba_solver.h"
#include "coba_filter.h"
#include "coba_comm.h"

#include <string.h>
#include <stdbool.h>

/* ============================================================================
 * Внутренние константы и состояния FSM
 * ============================================================================ */

/** Длительность полного периода цикла позиционирования: 25 мс (40 Гц) */
#define COBA_CYCLE_PERIOD_MS            25U

/** Длительность паузы для затухания акустических отражений на рамке (мс) */
#define COBA_REVERB_SETTLING_PAUSE_MS   4U

/** Максимальный таймаут ожидания захвата DMA: 12 мс (время захвата ~6 мс) */
#define COBA_ACQUISITION_TIMEOUT_MS     12U

/** Фазы конечного автомата цикла измерений */
typedef enum {
    COBA_FSM_IDLE = 0,             /**< Ожидание начала очередного фрейма */
    COBA_FSM_PROBE_T1_START,       /**< Старт оцифровки и пачки излучателя T1 (PE11) */
    COBA_FSM_PROBE_T1_WAIT_DMA,    /**< Ожидание 100% завершения захвата окна T1 */
    COBA_FSM_SETTLING_PAUSE,       /**< Пауза затухания эхо-сигналов и реверберации */
    COBA_FSM_PROBE_T2_START,       /**< Старт оцифровки и пачки излучателя T2 (PF13) */
    COBA_FSM_PROBE_T2_WAIT_DMA,    /**< Ожидание 100% завершения захвата окна T2 */
    COBA_FSM_PROCESS_AND_SOLVE     /**< ЦОС, трилатерация, отправка телеметрии и сырых данных */
} coba_fsm_state_t;

/* ============================================================================
 * Статические глобальные переменные и буферы обработки
 * ============================================================================ */

static volatile uint32_t s_system_ticks_ms = 0;
static uint16_t s_frame_counter = 0;

static coba_system_config_t s_system_config;
static coba_kalman_t s_kalman_filter;
static coba_dsp_config_t s_dsp_config;

static int16_t s_raw_samples[COBA_SAMPLES_PER_CHANNEL];
static float   s_input_samples[COBA_SAMPLES_PER_CHANNEL];
static float   s_filtered_signal[COBA_SAMPLES_PER_CHANNEL];
static float   s_envelope[COBA_SAMPLES_PER_CHANNEL];

static float s_dist_t1[COBA_RX_CHANNELS_NUM];
static float s_dist_t2[COBA_RX_CHANNELS_NUM];

/* ============================================================================
 * Прототипы локальных вспомогательных функций
 * ============================================================================ */

static void system_dwt_cycle_counter_init(void);
static void system_systick_init(void);
static void coba_systick_restore(void);
static void coba_system_setup_defaults(void);
static void coba_process_channel_tof(coba_emitter_id_t emitter,
                                     uint8_t rx_idx,
                                     float *out_distance_mm);

/* ============================================================================
 * Обработчики системных прерываний
 * ============================================================================ */

void SysTick_Handler(void) {
    s_system_ticks_ms++;
    coba_comm_eth_systick_hook();
}

static void system_dwt_cycle_counter_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT       = 0U;
}

static void system_systick_init(void) {
    system_core_clock_update();
    nvic_priority_group_config(NVIC_PRIORITY_GROUP_4);
    SysTick_Config(system_core_clock / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 0);
}

static void coba_systick_restore(void) {
    SysTick->LOAD = (system_core_clock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | 
                    SysTick_CTRL_TICKINT_Msk   | 
                    SysTick_CTRL_ENABLE_Msk;
    NVIC_SetPriority(SysTick_IRQn, 0);
}

static void coba_system_setup_defaults(void) {
    s_system_config.rx_pos[0].x = 0.0f;
    s_system_config.rx_pos[0].y = 0.0f;

    s_system_config.rx_pos[1].x = COBA_RECEIVER_FRAME_WIDTH_MM;
    s_system_config.rx_pos[1].y = 0.0f;

    s_system_config.rx_pos[2].x = COBA_RECEIVER_FRAME_WIDTH_MM;
    s_system_config.rx_pos[2].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

    s_system_config.rx_pos[3].x = 0.0f;
    s_system_config.rx_pos[3].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

    s_system_config.base_distance_mm     = COBA_BASE_DISTANCE_MM;
    s_system_config.tolerance_margin_mm = COBA_BASE_TOLERANCE_MARGIN_MM;
    s_system_config.hardware_delay_us   = COBA_HARDWARE_DELAY_US;

    s_system_config.temperature_celsius = 20.0f;
    s_system_config.sound_velocity_m_s  = coba_calc_sound_speed(s_system_config.temperature_celsius);

    coba_solver_init(&s_system_config);
    coba_filter_init(&s_kalman_filter, (float)COBA_CYCLE_PERIOD_MS * 0.001f);

    /* Конфигурация ЦОС */
    coba_dsp_config_default(&s_dsp_config);
    s_dsp_config.sound_speed_m_s   = s_system_config.sound_velocity_m_s;
    s_dsp_config.hardware_delay_us = s_system_config.hardware_delay_us;
}

static void coba_process_channel_tof(coba_emitter_id_t emitter,
                                     uint8_t rx_idx,
                                     float *out_distance_mm) {
    coba_tof_result_t tof_res;

    s_dsp_config.sound_speed_m_s   = s_system_config.sound_velocity_m_s;
    s_dsp_config.hardware_delay_us = s_system_config.hardware_delay_us;

    coba_receiver_extract_channel(emitter, rx_idx, s_raw_samples);
    for (uint32_t i = 0; i < COBA_SAMPLES_PER_CHANNEL; i++) {
        s_input_samples[i] = (float)s_raw_samples[i];
    }

    coba_dsp_process_channel(s_input_samples,
                             s_filtered_signal,
                             s_envelope,
                             COBA_SAMPLES_PER_CHANNEL,
                             &s_dsp_config,
                             &tof_res);

    if (tof_res.is_valid) {
        *out_distance_mm = tof_res.distance_mm;
    } else {
        *out_distance_mm = -1.0f;
    }
}

int main(void) {
    /* 1. Настройка системного тактирования на 250 МГц (HEXT 8 МГц -> PLL) */
    system_clock_config();

    /* 2. Инициализация DWT и системного таймера 1 мс */
    system_systick_init();
    system_dwt_cycle_counter_init();

    /* 3. Калибровочные параметры системы */
    coba_system_setup_defaults();

    /* 4. Инициализация периферийных узлов */
    coba_emitter_init();   /* PE11 (T1) и PF13 (T2) */
    coba_receiver_init();  /* ADC1/ADC2 DMA */
    coba_comm_init();      /* Ethernet RMII EMAC DMA UDP + USART1 */

    coba_systick_restore();

    coba_fsm_state_t fsm_state = COBA_FSM_IDLE;
    uint32_t last_frame_time_ms = 0;
    uint32_t state_timeout_start_ms = 0;

    /* Главный цикл выполнения */
    while (1) {
        if ((SysTick->CTRL & (SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk)) != 
            (SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk)) {
            coba_systick_restore();
        }

        /* Неблокирующий опрос кольца RX DMA (ARP, ICMP Ping, UDP команды) */
        coba_comm_poll(&s_system_config, &s_kalman_filter);

        uint32_t current_time_ms = s_system_ticks_ms;

        switch (fsm_state) {
            case COBA_FSM_IDLE: {
                if ((current_time_ms - last_frame_time_ms) >= COBA_CYCLE_PERIOD_MS) {
                    last_frame_time_ms = current_time_ms;
                    s_frame_counter++;
                    fsm_state = COBA_FSM_PROBE_T1_START;
                }
                break;
            }

            case COBA_FSM_PROBE_T1_START: {
                coba_receiver_arm(COBA_EMITTER_1);
                coba_receiver_start_conversion();
                coba_emitter_trigger(COBA_EMITTER_1);

                state_timeout_start_ms = current_time_ms;
                fsm_state = COBA_FSM_PROBE_T1_WAIT_DMA;
                break;
            }

            case COBA_FSM_PROBE_T1_WAIT_DMA: {
                if (coba_receiver_is_completed(COBA_EMITTER_1)) {
                    state_timeout_start_ms = current_time_ms;
                    fsm_state = COBA_FSM_SETTLING_PAUSE;
                } else if ((current_time_ms - state_timeout_start_ms) >= COBA_ACQUISITION_TIMEOUT_MS) {
                    coba_receiver_abort(COBA_EMITTER_1);
                    fsm_state = COBA_FSM_IDLE;
                }
                break;
            }

            case COBA_FSM_SETTLING_PAUSE: {
                if ((current_time_ms - state_timeout_start_ms) >= COBA_REVERB_SETTLING_PAUSE_MS) {
                    fsm_state = COBA_FSM_PROBE_T2_START;
                }
                break;
            }

            case COBA_FSM_PROBE_T2_START: {
                coba_receiver_arm(COBA_EMITTER_2);
                coba_receiver_start_conversion();
                coba_emitter_trigger(COBA_EMITTER_2);

                state_timeout_start_ms = current_time_ms;
                fsm_state = COBA_FSM_PROBE_T2_WAIT_DMA;
                break;
            }

            case COBA_FSM_PROBE_T2_WAIT_DMA: {
                if (coba_receiver_is_completed(COBA_EMITTER_2)) {
                    fsm_state = COBA_FSM_PROCESS_AND_SOLVE;
                } else if ((current_time_ms - state_timeout_start_ms) >= COBA_ACQUISITION_TIMEOUT_MS) {
                    coba_receiver_abort(COBA_EMITTER_2);
                    fsm_state = COBA_FSM_IDLE;
                }
                break;
            }

            case COBA_FSM_PROCESS_AND_SOLVE: {
                if (coba_receiver_has_data(COBA_EMITTER_1) && coba_receiver_has_data(COBA_EMITTER_2)) {
                    for (uint8_t rx = 0; rx < COBA_RX_CHANNELS_NUM; rx++) {
                        coba_process_channel_tof(COBA_EMITTER_1, rx, &s_dist_t1[rx]);
                    }

                    for (uint8_t rx = 0; rx < COBA_RX_CHANNELS_NUM; rx++) {
                        coba_process_channel_tof(COBA_EMITTER_2, rx, &s_dist_t2[rx]);
                    }

                    coba_pose_solution_t raw_pose;
                    coba_pose_solution_t filtered_pose;

                    bool pose_ok = coba_solver_compute_pose(s_dist_t1, s_dist_t2, &raw_pose);

                    const float dt_sec = (float)COBA_CYCLE_PERIOD_MS * 0.001f;
                    coba_filter_update(&s_kalman_filter, &raw_pose, dt_sec, &filtered_pose);

                    if (!pose_ok) {
                        filtered_pose.frame_valid = false;
                    }

                    coba_comm_send_telemetry(&filtered_pose, current_time_ms);

                    coba_emitter_id_t stream_em;
                    uint8_t stream_ch;
                    if (coba_comm_get_active_stream_channel(&stream_em, &stream_ch)) {
                        coba_receiver_extract_channel(stream_em, stream_ch, s_raw_samples);
                        coba_comm_send_raw_channel(stream_em, stream_ch, s_raw_samples, s_frame_counter);
                        coba_comm_notify_frame_end();
                    }
                }

                fsm_state = COBA_FSM_IDLE;
                break;
            }

            default: {
                fsm_state = COBA_FSM_IDLE;
                break;
            }
        }
    }
}