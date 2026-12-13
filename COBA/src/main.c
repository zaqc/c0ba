/**
 * @file main.c
 * @brief Главный модуль системы акустического позиционирования УЗ датчика (C0BA)
 * @details Реализует конечный автомат циклов зондирования TDMA (50 Гц),
 *          сбор данных по DMA с двух АЦП (ADC1/ADC2), цифровую обработку
 *          сигналов ToF, трилатерацию положения излучателей T1/T2,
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

/** Длительность полного периода цикла позиционирования: 20 мс (50 Гц) */
#define COBA_CYCLE_PERIOD_MS            20U

/** Длительность паузы для затухания акустических отражений на рамке (мс) */
#define COBA_REVERB_SETTLING_PAUSE_MS   5U

/** Максимальный таймаут ожидания захвата DMA (мс) */
#define COBA_ACQUISITION_TIMEOUT_MS     8U

/** Фазы конечного автомата цикла измерений */
typedef enum {
    COBA_FSM_IDLE = 0,             /**< Ожидание начала очередного 20 мс фрейма */
    COBA_FSM_PROBE_T1_START,       /**< Старт оцифровки и пачки излучателя T1 (PE11) */
    COBA_FSM_PROBE_T1_WAIT_DMA,    /**< Ожидание завершения захвата окна оцифровки T1 */
    COBA_FSM_SETTLING_PAUSE,       /**< Пауза затухания эхо-сигналов и реверберации */
    COBA_FSM_PROBE_T2_START,       /**< Старт оцифровки и пачки излучателя T2 (PF13) */
    COBA_FSM_PROBE_T2_WAIT_DMA,    /**< Ожидание завершения захвата окна оцифровки T2 */
    COBA_FSM_PROCESS_AND_SOLVE     /**< ЦОС, расчет расстояний ToF, трилатерация и отправка */
} coba_fsm_state_t;

/* ============================================================================
 * Статические глобальные переменные и буферы обработки
 * ============================================================================ */

/* Системный счетчик времени в миллисекундах */
static volatile uint32_t s_system_ticks_ms = 0;
static uint16_t s_frame_counter = 0;

/* Конфигурация геометрии рамки и калибровочных констант системы */
static coba_system_config_t s_system_config;

/* Структура состояния фильтра Калмана */
static coba_kalman_t s_kalman_filter;

/* Буферы промежуточных сигналов для DSP (размещены в .bss во избежание переполнения стека) */
static int16_t s_raw_samples[COBA_SAMPLES_PER_CHANNEL];
static float   s_filtered_signal[COBA_SAMPLES_PER_CHANNEL];
static float   s_envelope[COBA_SAMPLES_PER_CHANNEL];

/* Массивы расчетных дистанций (в миллиметрах) */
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

/**
 * @brief Прерывание системного таймера SysTick (шаг 1 мс)
 */
void SysTick_Handler(void) {
    s_system_ticks_ms++;

    /* Фоновый хук сетевых интервалов Ethernet */
    coba_comm_eth_systick_hook();
}

/* ============================================================================
 * Инициализация и защита системного таймера ядра
 * ============================================================================ */

/**
 * @brief Включение аппаратного счетчика циклов DWT CYCCNT в ядре ARM Cortex-M4
 * @details Необходим для прецизионного формирования полупериодов 12.5 мкс пачки 40 кГц
 *          и независимых аппаратных задержек
 */
static void system_dwt_cycle_counter_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT       = 0U;
}

/**
 * @brief Инициализация таймера SysTick с периодом прерываний 1 миллисекунда
 * @details Устанавливает наивысший приоритет (0) в группе NVIC_PRIORITY_GROUP_4,
 *          гарантируя невозможность вытеснения или блокировки со стороны EMAC/Ethernet
 */
static void system_systick_init(void) {
    system_core_clock_update();

    /* Единая 4-битная группировка приоритетов прерываний */
    nvic_priority_group_config(NVIC_PRIORITY_GROUP_4);

    /* Инициализация таймера на 1 мс */
    SysTick_Config(system_core_clock / 1000U);

    /* Принудительно задаем наивысший приоритет SysTick */
    NVIC_SetPriority(SysTick_IRQn, 0);
}

/**
 * @brief Восстановление конфигурации прерывания SysTick
 * @details Вызывается после инициализации внешних библиотек и Ethernet,
 *          которые могут сбрасывать бит TICKINT функцией delay_ms()
 */
static void coba_systick_restore(void) {
    SysTick->LOAD = (system_core_clock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | 
                    SysTick_CTRL_TICKINT_Msk   | 
                    SysTick_CTRL_ENABLE_Msk;
    NVIC_SetPriority(SysTick_IRQn, 0);
}

/**
 * @brief Настройка геометрии калиброванной рамки и термокомпенсации
 */
static void coba_system_setup_defaults(void) {
    /* Геометрические координаты калиброванной рамки на рельсе */
    s_system_config.rx_pos[0].x = 0.0f;
    s_system_config.rx_pos[0].y = 0.0f;

    s_system_config.rx_pos[1].x = COBA_RECEIVER_FRAME_WIDTH_MM;
    s_system_config.rx_pos[1].y = 0.0f;

    s_system_config.rx_pos[2].x = COBA_RECEIVER_FRAME_WIDTH_MM;
    s_system_config.rx_pos[2].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

    s_system_config.rx_pos[3].x = 0.0f;
    s_system_config.rx_pos[3].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

    /* Конструктивные параметры базы излучателей на корпусе ПЭП 2.5 МГц */
    s_system_config.base_distance_mm     = COBA_BASE_DISTANCE_MM;
    s_system_config.tolerance_margin_mm = COBA_BASE_TOLERANCE_MARGIN_MM;
    s_system_config.hardware_delay_us   = COBA_HARDWARE_DELAY_US;

    /* Температура среды по умолчанию (20 C) и расчет скорости звука */
    s_system_config.temperature_celsius = 20.0f;
    s_system_config.sound_velocity_m_s  = coba_calc_sound_speed(s_system_config.temperature_celsius);

    /* Инициализация модуля решения трилатерации и фильтра Калмана */
    coba_solver_init(&s_system_config);
    coba_filter_init(&s_kalman_filter, (float)COBA_CYCLE_PERIOD_MS * 0.001f);
}

/**
 * @brief Обработка отсчетов одиночного приемного канала для расчета ToF
 * @param emitter Идентификатор излучателя (T1 или T2)
 * @param rx_idx Индекс приемника (0..3)
 * @param out_distance_mm Выходное расчетное расстояние (мм)
 */
static void coba_process_channel_tof(coba_emitter_id_t emitter,
                                     uint8_t rx_idx,
                                     float *out_distance_mm) {
    coba_tof_result_t tof_res;

    /* 1. Извлечение деинтерливированных данных АЦП */
    coba_receiver_extract_channel(emitter, rx_idx, s_raw_samples);

    /* 2. Цифровая полосовая фильтрация 40 кГц */
    coba_dsp_bandpass_filter(s_raw_samples, s_filtered_signal, COBA_SAMPLES_PER_CHANNEL);

    /* 3. Квадратурное выделение огибающей */
    coba_dsp_extract_envelope(s_filtered_signal, s_envelope, COBA_SAMPLES_PER_CHANNEL);

    /* 4. Поиск порога и субдискретный фазовый расчет ToF */
    coba_dsp_estimate_tof(s_filtered_signal,
                          s_envelope,
                          COBA_SAMPLES_PER_CHANNEL,
                          s_system_config.sound_velocity_m_s,
                          s_system_config.hardware_delay_us,
                          &tof_res);

    if (tof_res.is_valid) {
        *out_distance_mm = tof_res.distance_meters * 1000.0f;
    } else {
        *out_distance_mm = -1.0f;
    }
}

/* ============================================================================
 * Точка входа в программу
 * ============================================================================ */

int main(void) {
    /* 1. Настройка системного тактирования микроконтроллера на 250 МГц (HEXT 8 МГц -> PLL 250 МГц) */
    system_clock_config();

    /* 2. Инициализация низкоуровневых систем ядра и тактирования */
    system_systick_init();
    system_dwt_cycle_counter_init();

    /* 3. Инициализация параметров геометрии, базы и термокомпенсации */
    coba_system_setup_defaults();

    /* 4. Инициализация периферийных аппаратных модулей C0BA */
    coba_emitter_init();   /* PE11 (T1) и PF13 (T2) */
    coba_receiver_init();  /* ADC1 (PA0, PC0), ADC2 (PC2, PC3), DMA1, DMA2, DMAMUX */
    coba_comm_init();      /* Ethernet (RMII EMAC DMA UDP) + резервный USART1 */

    /* Восстановление SysTick после инициализации EMAC / PHY */
    coba_systick_restore();

    /* Переменные состояния FSM */
    coba_fsm_state_t fsm_state = COBA_FSM_IDLE;
    uint32_t last_frame_time_ms = 0;
    uint32_t state_timeout_start_ms = 0;

    /* Главный исполнительный цикл системы */
    while (1) {
        /* Сторожевой контроль: автоматическое восстановление SysTick при сбое сторонними драйверами */
        if ((SysTick->CTRL & (SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk)) != 
            (SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk)) {
            coba_systick_restore();
        }

        /* Неблокирующий опрос входящих пакетов: ARP и UDP команд настройки */
        coba_comm_poll(&s_system_config, &s_kalman_filter);

        uint32_t current_time_ms = s_system_ticks_ms;

        switch (fsm_state) {
            /* ----------------------------------------------------------------
             * Состояние 0: Ожидание начала цикла (частота повторения 50 Гц)
             * ---------------------------------------------------------------- */
            case COBA_FSM_IDLE: {
                if ((current_time_ms - last_frame_time_ms) >= COBA_CYCLE_PERIOD_MS) {
                    last_frame_time_ms = current_time_ms;
                    s_frame_counter++;
                    fsm_state = COBA_FSM_PROBE_T1_START;
                }
                break;
            }

            /* ----------------------------------------------------------------
             * Фаза 1: Зондирование излучателем T1 (PE11)
             * ---------------------------------------------------------------- */
            case COBA_FSM_PROBE_T1_START: {
                /* Подготовка и включение каналов DMA для приема T1 */
                coba_receiver_arm(COBA_EMITTER_1);

                /* Запуск оцифровки АЦП по софтовому/аппаратному триггеру */
                coba_receiver_start_conversion();

                /* Генерация 6 периодов 40 кГц на выводе PE11 */
                coba_emitter_trigger(COBA_EMITTER_1);

                state_timeout_start_ms = current_time_ms;
                fsm_state = COBA_FSM_PROBE_T1_WAIT_DMA;
                break;
            }

            /* ----------------------------------------------------------------
             * Ожидание завершения оцифровки окна захвата 5 мс для T1
             * ---------------------------------------------------------------- */
            case COBA_FSM_PROBE_T1_WAIT_DMA: {
                if (coba_receiver_is_completed(COBA_EMITTER_1)) {
                    state_timeout_start_ms = current_time_ms;
                    fsm_state = COBA_FSM_SETTLING_PAUSE;
                } else if ((current_time_ms - state_timeout_start_ms) > COBA_ACQUISITION_TIMEOUT_MS) {
                    state_timeout_start_ms = current_time_ms;
                    fsm_state = COBA_FSM_SETTLING_PAUSE;
                }
                break;
            }

            /* ----------------------------------------------------------------
             * Фаза 2: Пауза затухания акустических отражений на рамке
             * ---------------------------------------------------------------- */
            case COBA_FSM_SETTLING_PAUSE: {
                if ((current_time_ms - state_timeout_start_ms) >= COBA_REVERB_SETTLING_PAUSE_MS) {
                    fsm_state = COBA_FSM_PROBE_T2_START;
                }
                break;
            }

            /* ----------------------------------------------------------------
             * Фаза 3: Зондирование излучателем T2 (PF13)
             * ---------------------------------------------------------------- */
            case COBA_FSM_PROBE_T2_START: {
                /* Подготовка и включение каналов DMA для приема T2 */
                coba_receiver_arm(COBA_EMITTER_2);

                /* Запуск синхронной конверсии АЦП */
                coba_receiver_start_conversion();

                /* Генерация 6 периодов 40 кГц на выводе PF13 */
                coba_emitter_trigger(COBA_EMITTER_2);

                state_timeout_start_ms = current_time_ms;
                fsm_state = COBA_FSM_PROBE_T2_WAIT_DMA;
                break;
            }

            /* ----------------------------------------------------------------
             * Ожидание завершения оцифровки окна захвата 5 мс для T2
             * ---------------------------------------------------------------- */
            case COBA_FSM_PROBE_T2_WAIT_DMA: {
                if (coba_receiver_is_completed(COBA_EMITTER_2)) {
                    fsm_state = COBA_FSM_PROCESS_AND_SOLVE;
                } else if ((current_time_ms - state_timeout_start_ms) > COBA_ACQUISITION_TIMEOUT_MS) {
                    fsm_state = COBA_FSM_PROCESS_AND_SOLVE;
                }
                break;
            }

            /* ----------------------------------------------------------------
             * Фаза 4 и 5: DSP обработка ToF, трилатерация, фильтрация и передача
             * ---------------------------------------------------------------- */
            case COBA_FSM_PROCESS_AND_SOLVE: {
                /* Расчет дистанций от излучателя T1 */
                for (uint8_t rx = 0; rx < COBA_RX_CHANNELS_NUM; rx++) {
                    coba_process_channel_tof(COBA_EMITTER_1, rx, &s_dist_t1[rx]);
                }

                /* Расчет дистанций от излучателя T2 */
                for (uint8_t rx = 0; rx < COBA_RX_CHANNELS_NUM; rx++) {
                    coba_process_channel_tof(COBA_EMITTER_2, rx, &s_dist_t2[rx]);
                }

                /* Геометрический решатель: трилатерация, длина базы и угол yaw */
                coba_pose_solution_t raw_pose;
                coba_pose_solution_t filtered_pose;

                bool pose_ok = coba_solver_compute_pose(s_dist_t1, s_dist_t2, &raw_pose);

                /* Фильтрация Калмана по координатам (X, Y) и углу поворота Theta */
                const float dt_sec = (float)COBA_CYCLE_PERIOD_MS * 0.001f;
                coba_filter_update(&s_kalman_filter, &raw_pose, dt_sec, &filtered_pose);

                if (!pose_ok) {
                    filtered_pose.frame_valid = false;
                }

                /* Отправка кадра телеметрии */
                coba_comm_send_telemetry(&filtered_pose, current_time_ms);

                /* 
                 * Потоковая передача сырых отсчетов выбранного канала:
                 * Передает все 10 фрагментов (полные 5000 точек) одного канала за фрейм,
                 * гарантируя стабильный такт 50 Гц генерации импульсов.
                 */
                coba_emitter_id_t stream_em;
                uint8_t stream_ch;
                if (coba_comm_get_active_stream_channel(&stream_em, &stream_ch)) {
                    coba_receiver_extract_channel(stream_em, stream_ch, s_raw_samples);
                    coba_comm_send_raw_channel(stream_em, stream_ch, s_raw_samples, s_frame_counter);
                    coba_comm_notify_frame_end();
                }

                /* Возврат в режим ожидания следующего фрейма */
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