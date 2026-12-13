#include "coba_solver.h"
#include <math.h>

static coba_system_config_t s_config;

void coba_solver_init(const coba_system_config_t *sys_cfg) {
    if (sys_cfg != NULL) {
        s_config = *sys_cfg;
    } else {
        /* Инициализация калибровочной сетки по умолчанию */
        s_config.rx_pos[0].x = 0.0f;
        s_config.rx_pos[0].y = 0.0f;

        s_config.rx_pos[1].x = COBA_RECEIVER_FRAME_WIDTH_MM;
        s_config.rx_pos[1].y = 0.0f;

        s_config.rx_pos[2].x = COBA_RECEIVER_FRAME_WIDTH_MM;
        s_config.rx_pos[2].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

        s_config.rx_pos[3].x = 0.0f;
        s_config.rx_pos[3].y = COBA_RECEIVER_FRAME_HEIGHT_MM;

        s_config.base_distance_mm = COBA_BASE_DISTANCE_MM;
        s_config.tolerance_margin_mm = COBA_BASE_TOLERANCE_MARGIN_MM;
        s_config.hardware_delay_us = COBA_HARDWARE_DELAY_US;
    }
}

void coba_solver_get_config(coba_system_config_t *out_cfg) {
    if (out_cfg != NULL) {
        *out_cfg = s_config;
    }
}

void coba_solver_set_config(const coba_system_config_t *new_cfg) {
    if (new_cfg != NULL) {
        s_config = *new_cfg;
    }
}

bool coba_solver_trilaterate(const float distances[COBA_RX_CHANNELS_NUM], coba_point2d_t *out_pos) {
    /*
     * Итерационный метод Гаусса-Ньютона минимизации невязки:
     * r_i = sqrt((x - x_i)^2 + (y - y_i)^2) - d_i
     */
    float x = COBA_RECEIVER_FRAME_WIDTH_MM * 0.5f;
    float y = COBA_RECEIVER_FRAME_HEIGHT_MM * 0.5f;

    const uint32_t max_iterations = 12;
    for (uint32_t iter = 0; iter < max_iterations; iter++) {
        float jtj[2][2] = {0.0f};
        float jtr[2] = {0.0f};

        for (uint32_t i = 0; i < COBA_RX_CHANNELS_NUM; i++) {
            float dx = x - s_config.rx_pos[i].x;
            float dy = y - s_config.rx_pos[i].y;
            float calc_dist = sqrtf(dx * dx + dy * dy);
            if (calc_dist < 1.0e-3f) {
                calc_dist = 1.0e-3f;
            }

            float r = calc_dist - distances[i];
            float jx = dx / calc_dist;
            float jy = dy / calc_dist;

            jtj[0][0] += jx * jx;
            jtj[0][1] += jx * jy;
            jtj[1][0] += jy * jx;
            jtj[1][1] += jy * jy;

            jtr[0] += jx * r;
            jtr[1] += jy * r;
        }

        /* Обращение матрицы 2x2 */
        float det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0];
        if (fabsf(det) < 1.0e-6f) {
            return false;
        }

        float inv_det = 1.0f / det;
        float delta_x = -(jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) * inv_det;
        float delta_y = -(-jtj[1][0] * jtr[0] + jtj[0][0] * jtr[1]) * inv_det;

        x += delta_x;
        y += delta_y;

        if ((delta_x * delta_x + delta_y * delta_y) < 1.0e-4f) {
            break;
        }
    }

    out_pos->x = x;
    out_pos->y = y;
    return true;
}

bool coba_solver_compute_pose(const float d_t1[COBA_RX_CHANNELS_NUM],
                              const float d_t2[COBA_RX_CHANNELS_NUM],
                              coba_pose_solution_t *out_pose) {
    coba_point2d_t p1, p2;

    if (!coba_solver_trilaterate(d_t1, &p1) || !coba_solver_trilaterate(d_t2, &p2)) {
        out_pose->frame_valid = false;
        return false;
    }

    out_pose->t1_pos = p1;
    out_pose->t2_pos = p2;

    /* Расчет геометрической длины базы между излучателями */
    float dx = p2.x - p1.x;
    float dy = p2.y - p1.y;
    float current_base_len = sqrtf(dx * dx + dy * dy);
    out_pose->base_error = fabsf(current_base_len - s_config.base_distance_mm);

    /* Sanity Check базы */
    if (out_pose->base_error > s_config.tolerance_margin_mm) {
        out_pose->frame_valid = false;
        return false;
    }

    /* Расчет центра ПЭП и азимутального угла разворота (рыскания) */
    out_pose->center_pos.x = (p1.x + p2.x) * 0.5f;
    out_pose->center_pos.y = (p1.y + p2.y) * 0.5f;
    out_pose->yaw_angle    = atan2f(dy, dx);
    out_pose->frame_valid  = true;

    return true;
}