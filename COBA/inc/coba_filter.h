#ifndef COBA_FILTER_H
#define COBA_FILTER_H

#include "coba_solver.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Структура вектора состояния фильтра Калмана:
 * x = [X, Y, Theta, Vx, Vy, Vtheta]^T
 */
typedef struct {
    float state[6];     /* Оценка состояния */
    float p_cov[6][6];  /* Ковариационная матрица ошибки */
    float q_proc[6];    /* Дисперсия шума процесса */
    float r_meas[3];    /* Дисперсия шума измерений (X, Y, Theta) */
} coba_kalman_t;

/**
 * @brief Инициализация фильтра Калмана
 */
void coba_filter_init(coba_kalman_t *filter, float dt_seconds);

/**
 * @brief Шаг предсказания и коррекции измерений
 * @param filter Указатель на структуру фильтра
 * @param meas Измеренное пространственное положение
 * @param dt_seconds Дельта времени
 * @param out_filtered_pose Отфильтрованные координаты и угол
 */
void coba_filter_update(coba_kalman_t *filter,
                        const coba_pose_solution_t *meas,
                        float dt_seconds,
                        coba_pose_solution_t *out_filtered_pose);

#ifdef __cplusplus
}
#endif

#endif /* COBA_FILTER_H */