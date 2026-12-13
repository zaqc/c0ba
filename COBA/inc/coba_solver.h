#ifndef COBA_SOLVER_H
#define COBA_SOLVER_H

#include "coba_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    coba_point2d_t t1_pos;      /* Позиция T1 (мм) */
    coba_point2d_t t2_pos;      /* Позиция T2 (мм) */
    coba_point2d_t center_pos;  /* Центральная точка ввода датчика (Xc, Yc) */
    float          yaw_angle;   /* Угол поворота (рад), [-pi, pi] */
    float          base_error;  /* Ошибка длины калиброванной базы (мм) */
    bool           frame_valid; /* Результат прохождения Sanity Check */
} coba_pose_solution_t;

/**
 * @brief Инициализация параметров геометрии калиброванной рамки
 */
void coba_solver_init(const coba_system_config_t *sys_cfg);

/**
 * @brief Получение текущей конфигурации решателя
 */
void coba_solver_get_config(coba_system_config_t *out_cfg);

/**
 * @brief Динамическое обновление геометрических параметров рамки и базы
 */
void coba_solver_set_config(const coba_system_config_t *new_cfg);

/**
 * @brief Трилатерация положения излучателя по 4 измеренным дистанциям
 * @param distances Массив дистанций [d0, d1, d2, d3] в миллиметрах
 * @param out_pos Выходная оценка положения (x, y)
 * @return true если решение сошлось
 */
bool coba_solver_trilaterate(const float distances[COBA_RX_CHANNELS_NUM], coba_point2d_t *out_pos);

/**
 * @brief Комплексное определение координат и ориентации датчика по 8 дистанциям
 * @param d_t1 Дистанции от T1 до R0..R3 (мм)
 * @param d_t2 Дистанции от T2 до R0..R3 (мм)
 * @param out_pose Выходной вектор позиции и угла датчика
 * @return true если расчет успешно прошел все геометрические допуски
 */
bool coba_solver_compute_pose(const float d_t1[COBA_RX_CHANNELS_NUM],
                              const float d_t2[COBA_RX_CHANNELS_NUM],
                              coba_pose_solution_t *out_pose);

#ifdef __cplusplus
}
#endif

#endif /* COBA_SOLVER_H */