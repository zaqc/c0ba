#ifndef COBA_COMM_H
#define COBA_COMM_H

#include "at32f435_437.h"
#include "coba_solver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COBA_COMM_HEADER_BYTE   0xAA55U

#pragma pack(push, 1)
typedef struct {
    uint16_t header;       /* Сигнатура пакета: 0xAA55 */
    uint32_t timestamp_ms; /* Метка времени */
    float    pos_x_mm;     /* Координата X центра ПЭП */
    float    pos_y_mm;     /* Координата Y центра ПЭП */
    float    yaw_rad;      /* Азимутальный угол разворота */
    float    base_err_mm;  /* Невязка длины базы */
    uint8_t  status_flags; /* Битовая маска валидности и качества */
    uint16_t crc16;        /* Контрольная сумма CRC-16-CCITT */
} coba_telemetry_packet_t;
#pragma pack(pop)

/**
 * @brief Инициализация интерфейса передачи телеметрии (USART1 + DMA)
 */
void coba_comm_init(void);

/**
 * @brief Отправка кадра телеметрии дефектоскопу
 * @param pose Положение и ориентация датчика
 * @param timestamp_ms Временная метка кадра
 */
void coba_comm_send_telemetry(const coba_pose_solution_t *pose, uint32_t timestamp_ms);

#ifdef __cplusplus
}
#endif

#endif /* COBA_COMM_H */