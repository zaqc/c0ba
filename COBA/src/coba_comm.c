#include "coba_comm.h"
#include <string.h>

/* ============================================================================
 * Конфигурация USART1 (резервный / мониторинговый канал)
 * ============================================================================ */
#define COMM_USART                  USART1
#define COMM_USART_CRM              CRM_USART1_PERIPH_CLOCK
#define COMM_GPIO_PORT              GPIOA
#define COMM_GPIO_CRM               CRM_GPIOA_PERIPH_CLOCK
#define COMM_TX_PIN                 GPIO_PINS_9
#define COMM_TX_PIN_SOURCE          GPIO_PINS_SOURCE9
#define COMM_TX_MUX                 GPIO_MUX_7

static coba_telemetry_packet_t s_tx_packet;
static coba_system_config_t   *s_p_active_cfg = NULL;
static coba_kalman_t          *s_p_active_kalman = NULL;
static volatile bool           s_config_changed_flag = false;

static uint16_t coba_comm_calc_crc16(const uint8_t *data, uint32_t length) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

static void coba_comm_usart_init(void) {
    gpio_init_type gpio_init_struct;

    crm_periph_clock_enable(COMM_GPIO_CRM, TRUE);
    crm_periph_clock_enable(COMM_USART_CRM, TRUE);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;
    gpio_init_struct.gpio_pins           = COMM_TX_PIN;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;
    gpio_init(COMM_GPIO_PORT, &gpio_init_struct);

    gpio_pin_mux_config(COMM_GPIO_PORT, COMM_TX_PIN_SOURCE, COMM_TX_MUX);

    /* USART 115200 8N1 */
    usart_init(COMM_USART, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_parity_selection_config(COMM_USART, USART_PARITY_NONE);
    usart_transmitter_enable(COMM_USART, TRUE);
    usart_enable(COMM_USART, TRUE);
}

/**
 * @brief Обработчик входящих пакетов UDP, зарегистрированный в coba_net
 */
static void coba_comm_udp_rx_handler(const uint8_t *payload,
                                     uint16_t len,
                                     const uint8_t src_ip[4],
                                     uint16_t src_port) {
    (void)src_ip;
    (void)src_port;

    if (len < sizeof(coba_config_packet_t) || s_p_active_cfg == NULL) {
        return;
    }

    const coba_config_packet_t *cmd = (const coba_config_packet_t *)payload;
    if (cmd->header != COBA_CMD_HEADER_BYTE) {
        return;
    }

    uint16_t calc_crc = coba_comm_calc_crc16(payload, sizeof(coba_config_packet_t) - sizeof(uint16_t));
    if (calc_crc != cmd->crc16) {
        return;
    }

    coba_config_packet_t resp;
    memset(&resp, 0, sizeof(resp));
    resp.header = COBA_CMD_HEADER_BYTE;
    resp.status = 0;

    switch (cmd->cmd_id) {
        case COBA_CMD_ID_SET_CONFIG: {
            if (cmd->frame_width_mm > 10.0f && cmd->frame_height_mm > 10.0f) {
                s_p_active_cfg->rx_pos[1].x = cmd->frame_width_mm;
                s_p_active_cfg->rx_pos[2].x = cmd->frame_width_mm;
                s_p_active_cfg->rx_pos[2].y = cmd->frame_height_mm;
                s_p_active_cfg->rx_pos[3].y = cmd->frame_height_mm;
            }

            if (cmd->base_distance_mm > 5.0f) {
                s_p_active_cfg->base_distance_mm = cmd->base_distance_mm;
            }

            if (cmd->tolerance_margin_mm > 0.1f) {
                s_p_active_cfg->tolerance_margin_mm = cmd->tolerance_margin_mm;
            }

            if (cmd->temperature_celsius >= -50.0f && cmd->temperature_celsius <= 80.0f) {
                s_p_active_cfg->temperature_celsius = cmd->temperature_celsius;
                s_p_active_cfg->sound_velocity_m_s  = coba_calc_sound_speed(cmd->temperature_celsius);
            }

            if (cmd->hardware_delay_us >= 0.0f) {
                s_p_active_cfg->hardware_delay_us = cmd->hardware_delay_us;
            }

            coba_solver_set_config(s_p_active_cfg);
            if (s_p_active_kalman != NULL) {
                coba_filter_init(s_p_active_kalman, 0.020f);
            }

            s_config_changed_flag = true;
            resp.cmd_id = COBA_CMD_ID_CONFIG_RESP;
            break;
        }

        case COBA_CMD_ID_GET_CONFIG: {
            resp.cmd_id = COBA_CMD_ID_CONFIG_RESP;
            break;
        }

        case COBA_CMD_ID_RESET_FILTER: {
            if (s_p_active_kalman != NULL) {
                coba_filter_init(s_p_active_kalman, 0.020f);
            }
            resp.cmd_id = COBA_CMD_ID_CONFIG_RESP;
            break;
        }

        default:
            resp.status = 1;
            resp.cmd_id = cmd->cmd_id;
            break;
    }

    resp.frame_width_mm      = s_p_active_cfg->rx_pos[1].x;
    resp.frame_height_mm     = s_p_active_cfg->rx_pos[2].y;
    resp.base_distance_mm    = s_p_active_cfg->base_distance_mm;
    resp.tolerance_margin_mm = s_p_active_cfg->tolerance_margin_mm;
    resp.temperature_celsius = s_p_active_cfg->temperature_celsius;
    resp.hardware_delay_us   = s_p_active_cfg->hardware_delay_us;
    resp.sound_velocity_m_s  = s_p_active_cfg->sound_velocity_m_s;

    resp.crc16 = coba_comm_calc_crc16((const uint8_t *)&resp,
                                      sizeof(coba_config_packet_t) - sizeof(uint16_t));

    coba_net_send_udp((const uint8_t *)&resp, sizeof(coba_config_packet_t));
}

void coba_comm_init(void) {
    coba_comm_usart_init();

    /* Инициализация модуля coba_net и регистрация колбэка */
    coba_net_init();
    coba_net_set_udp_callback(coba_comm_udp_rx_handler);
}

bool coba_comm_poll(coba_system_config_t *sys_cfg, coba_kalman_t *kalman) {
    s_p_active_cfg = sys_cfg;
    s_p_active_kalman = kalman;
    s_config_changed_flag = false;

    /* Опрос сетевого стека */
    coba_net_poll();

    return s_config_changed_flag;
}

void coba_comm_send_telemetry(const coba_pose_solution_t *pose, uint32_t timestamp_ms) {
    s_tx_packet.header       = COBA_COMM_HEADER_BYTE;
    s_tx_packet.timestamp_ms = timestamp_ms;
    s_tx_packet.pos_x_mm     = pose->center_pos.x;
    s_tx_packet.pos_y_mm     = pose->center_pos.y;
    s_tx_packet.yaw_rad      = pose->yaw_angle;
    s_tx_packet.base_err_mm  = pose->base_error;
    s_tx_packet.status_flags = pose->frame_valid ? 0x01 : 0x00;

    s_tx_packet.crc16 = coba_comm_calc_crc16((const uint8_t *)&s_tx_packet,
                                            sizeof(coba_telemetry_packet_t) - sizeof(uint16_t));

    /* 1. Отправка UDP через coba_net */
    coba_net_send_udp((const uint8_t *)&s_tx_packet, sizeof(coba_telemetry_packet_t));

    /* 2. Резервная передача по USART1 */
    const uint8_t *p_byte = (const uint8_t *)&s_tx_packet;
    for (uint32_t i = 0; i < sizeof(coba_telemetry_packet_t); i++) {
        while (usart_flag_get(COMM_USART, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(COMM_USART, p_byte[i]);
    }
}

void coba_comm_eth_systick_hook(void) {
    coba_net_systick_hook();
}

bool coba_comm_eth_is_linked(void) {
    return coba_net_is_linked();
}