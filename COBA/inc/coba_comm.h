#ifndef COBA_COMM_H
#define COBA_COMM_H

#include "at32f435_437.h"
#include "coba_solver.h"
#include "coba_filter.h"
#include "coba_net.h"
#include "coba_emitter.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COBA_COMM_HEADER_BYTE       0xAA55U  /* Заголовок телеметрии */
#define COBA_RAW_HEADER_BYTE        0xAA56U  /* Заголовок сырых данных оцифровки */
#define COBA_CMD_HEADER_BYTE        0x55AAU  /* Заголовок пакетов команд управления */

/* Специальные значения маски выбора передаваемого канала */
#define COBA_STREAM_ALL_CHANNELS    0xFFU    /* Циклическая передача всех 8 каналов по очереди */

/* ============================================================================
 * Идентификаторы команд UDP протокола управления
 * ============================================================================ */
typedef enum {
    COBA_CMD_ID_SET_CONFIG      = 0x01, /* Установка геометрии и калибровочных констант */
    COBA_CMD_ID_GET_CONFIG      = 0x02, /* Запрос текущей конфигурации */
    COBA_CMD_ID_RESET_FILTER    = 0x03, /* Сброс фильтра Калмана */
    COBA_CMD_ID_SET_RAW_STREAM  = 0x04, /* Включение/выключение потока сырых данных */
    COBA_CMD_ID_CONFIG_RESP     = 0x82, /* Ответ хосту с текущими параметрами */
    COBA_CMD_ID_RAW_STREAM_RESP = 0x84  /* Подтверждение статуса потока сырых данных */
} coba_cmd_id_t;

#pragma pack(push, 1)
/**
 * @brief Пакет телеметрии положения и ориентации датчика (50 Гц)
 */
typedef struct {
    uint16_t header;       /* Сигнатура пакета телеметрии: 0xAA55 */
    uint32_t timestamp_ms; /* Метка времени */
    float    pos_x_mm;     /* Координата X центра ПЭП */
    float    pos_y_mm;     /* Координата Y центра ПЭП */
    float    yaw_rad;      /* Азимутальный угол разворота */
    float    base_err_mm;  /* Невязка длины базы */
    uint8_t  status_flags; /* Битовая маска валидности и качества */
    uint16_t crc16;        /* Контрольная сумма CRC-16-CCITT */
} coba_telemetry_packet_t;

/**
 * @brief Пакет настроек и управления
 */
typedef struct {
    uint16_t header;              /* Сигнатура пакета настроек: 0x55AA */
    uint8_t  cmd_id;              /* Идентификатор команды coba_cmd_id_t */
    uint8_t  status;              /* 0: OK, >0: Код ошибки */
    float    frame_width_mm;      /* Ширина калиброванной рамки (мм) */
    float    frame_height_mm;     /* Высота калиброванной рамки (мм) */
    float    base_distance_mm;    /* Базовое расстояние между T1 и T2 (мм) */
    float    tolerance_margin_mm; /* Допуск невязки базы (мм) */
    float    temperature_celsius; /* Температура среды для термокомпенсации (C) */
    float    hardware_delay_us;   /* Аппаратная задержка фильтров/тракта (мкс) */
    float    sound_velocity_m_s;  /* Расчетная скорость звука (м/с) */
    uint16_t crc16;               /* Контрольная сумма CRC-16-CCITT */
} coba_config_packet_t;

/**
 * @brief Пакет управления потоком сырых данных
 */
typedef struct {
    uint16_t header;              /* 0x55AA */
    uint8_t  cmd_id;              /* 0x04: COBA_CMD_ID_SET_RAW_STREAM */
    uint8_t  stream_enable;       /* 0 = выключен, 1 = включен */
    uint8_t  channel_select;      /* 0..3 (T1: R0..R3), 4..7 (T2: R0..R3), 0xFF = все каналы циклически */
    uint8_t  decimation;          /* Коэффициент прореживания (1 = 1 МГц) */
    uint16_t reserved;
    uint16_t crc16;
} stream_cmd_packet_t;

/**
 * @brief Полный пакет сырых данных оцифровки ультразвукового канала (10 010 байт UDP payload)
 * Передается как единый большой UDP-пакет, автоматически фрагментируемый IP-стеком
 */
typedef struct {
    uint16_t header;                               /* 0xAA56 */
    uint16_t frame_id;                            /* Номер фрейма измерения */
    uint8_t  emitter;                             /* 0 = T1, 1 = T2 */
    uint8_t  channel;                             /* 0 = R0, 1 = R1, 2 = R2, 3 = R3 */
    uint16_t samples_count;                       /* 5000 отсчетов */
    int16_t  samples[COBA_SAMPLES_PER_CHANNEL];   /* 5000 отсчетов * 2 = 10 000 байт */
    uint16_t crc16;                               /* Контрольная сумма CRC-16 */
} coba_raw_frame_packet_t;
#pragma pack(pop)

/**
 * @brief Инициализация интерфейсов связи
 */
void coba_comm_init(void);

/**
 * @brief Неблокирующий опрос входящих пакетов
 */
bool coba_comm_poll(coba_system_config_t *sys_cfg, coba_kalman_t *kalman);

/**
 * @brief Отправка кадра телеметрии дефектоскопу по Ethernet UDP и резервному USART
 */
void coba_comm_send_telemetry(const coba_pose_solution_t *pose, uint32_t timestamp_ms);

/**
 * @brief Проверка, включен ли режим потоковой передачи сырых отсчетов
 */
bool coba_comm_is_raw_stream_enabled(void);

/**
 * @brief Получение активного канала для передачи в текущем кадре
 */
bool coba_comm_get_active_stream_channel(coba_emitter_id_t *out_emitter, uint8_t *out_channel);

/**
 * @brief Отправка полной оцифровки выбранного канала (10 010 байт) фрагментированной UDP-датаграммой
 */
void coba_comm_send_raw_channel(coba_emitter_id_t emitter,
                                uint8_t channel,
                                const int16_t *samples,
                                uint16_t frame_id);

/**
 * @brief Уведомление о завершении кадра измерений для ротации каналов
 */
void coba_comm_notify_frame_end(void);

/**
 * @brief Хук сетевого таймера, вызываемый из SysTick_Handler
 */
void coba_comm_eth_systick_hook(void);

/**
 * @brief Проверка статуса аппаратного соединения Ethernet PHY
 */
bool coba_comm_eth_is_linked(void);

#ifdef __cplusplus
}
#endif

#endif /* COBA_COMM_H */