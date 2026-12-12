#include "coba_filter.h"
#include <string.h>

void coba_filter_init(coba_kalman_t *filter, float dt_seconds) {
    (void)dt_seconds;
    memset(filter, 0, sizeof(coba_kalman_t));

    /* Инициализация диагонали ковариации начальной неопределенности */
    for (int i = 0; i < 6; i++) {
        filter->p_cov[i][i] = 10.0f;
    }

    /* Шум процесса (координаты, скорости) */
    filter->q_proc[0] = 0.05f;
    filter->q_proc[1] = 0.05f;
    filter->q_proc[2] = 0.01f;
    filter->q_proc[3] = 0.5f;
    filter->q_proc[4] = 0.5f;
    filter->q_proc[5] = 0.2f;

    /* Шум измерений (X [мм], Y [мм], Yaw [рад]) */
    filter->r_meas[0] = 0.35f;
    filter->r_meas[1] = 0.35f;
    filter->r_meas[2] = 0.02f;
}

void coba_filter_update(coba_kalman_t *filter,
                        const coba_pose_solution_t *meas,
                        float dt_seconds,
                        coba_pose_solution_t *out_filtered_pose) {
    /* 1. Predict step: x_k = F * x_{k-1} */
    filter->state[0] += filter->state[3] * dt_seconds;
    filter->state[1] += filter->state[4] * dt_seconds;
    filter->state[2] += filter->state[5] * dt_seconds;

    /* Обновление диагональных компонент ковариации процесса */
    for (int i = 0; i < 6; i++) {
        filter->p_cov[i][i] += filter->q_proc[i] * dt_seconds;
    }

    /* 2. Measurement update: если измерение валидно */
    if (meas->frame_valid) {
        float z[3] = {meas->center_pos.x, meas->center_pos.y, meas->yaw_angle};

        for (int i = 0; i < 3; i++) {
            float residual = z[i] - filter->state[i];
            float s = filter->p_cov[i][i] + filter->r_meas[i];
            float k = filter->p_cov[i][i] / s;

            filter->state[i]     += k * residual;
            filter->state[i + 3] += (k / dt_seconds) * residual * 0.1f;
            filter->p_cov[i][i]  *= (1.0f - k);
        }
    }

    out_filtered_pose->center_pos.x = filter->state[0];
    out_filtered_pose->center_pos.y = filter->state[1];
    out_filtered_pose->yaw_angle    = filter->state[2];
    out_filtered_pose->frame_valid  = meas->frame_valid;
    out_filtered_pose->base_error   = meas->base_error;
    out_filtered_pose->t1_pos       = meas->t1_pos;
    out_filtered_pose->t2_pos       = meas->t2_pos;
}