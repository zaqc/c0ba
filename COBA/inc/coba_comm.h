#ifndef COBA_COMM_H
#define COBA_COMM_H

#include "at32f435_437.h"
#include "coba_solver.h"
#include "coba_filter.h"
#include "coba_net.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COBA_COMM_HEADER_BYTE       0xAA55U
#define COBA_CMD_HEADER_BYTE        0x55AAU

/* ============================================================================
 * Идентификаторы команд UDP протокола управления
 * ============================================================================ */
typedef enum {
    COBA_CMD_ID_SET_CONFIG    = 0x01, /* Установка геометрии и калибровочных констант */
    COBA_CMD_ID_GET_CONFIG    = 0x02, /* Запрос текущей конфигурации */
    COBA_CMD_ID_RESET_FILTER  = 0x03, /* Сброс фильтра Калмана */
    COBA_CMD_ID_CONFIG_RESP   = 0x82  /* Ответ хосту с текущими параметрами */
} coba_cmd_id_t;

#pragma pack(push, 1)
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
#pragma pack(pop)

/**
 * @brief Инициализация интерфейсов связи (Ethernet сетевой стек + резервный USART1)
 */
void coba_comm_init(void);

/**
 * @brief Неблокирующий опрос входящих пакетов: вызов coba_net_poll() и разбор UDP команд
 * @param sys_cfg Указатель на структуру системной конфигурации для чтения/записи
 * @param kalman Указатель на фильтр Калмана
 * @return true если приняты и применены новые параметры
 */
bool coba_comm_poll(coba_system_config_t *sys_cfg, coba_kalman_t *kalman);

/**
 * @brief Отправка кадра телеметрии дефектоскопу по Ethernet UDP и резервному USART
 * @param pose Положение и ориентация датчика
 * @param timestamp_ms Временная метка кадра
 */
void coba_comm_send_telemetry(const coba_pose_solution_t *pose, uint32_t timestamp_ms);

/**
 * @brief Хук сетевого таймера, вызываемый из SysTick_Handler
 */
void coba_comm_eth_systick_hook(void);

/**
 * @brief Проверка статуса аппаратного соединения (Link Status) Ethernet PHY
 */
bool coba_comm_eth_is_linked(void);

#ifdef __cplusplus
}
#endif

#endif /* COBA_COMM_H */