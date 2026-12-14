#include "coba_comm.h"
#include <string.h>

/* ============================================================================
 * Конфигурация USART1 (резервный канал)
 * ============================================================================ */
#define COMM_USART                  USART1
#define COMM_USART_CRM              CRM_USART1_PERIPH_CLOCK
#define COMM_GPIO_PORT              GPIOA
#define COMM_GPIO_CRM               CRM_GPIOA_PERIPH_CLOCK
#define COMM_TX_PIN                 GPIO_PINS_9
#define COMM_TX_PIN_SOURCE          GPIO_PINS_SOURCE9
#define COMM_TX_MUX                 GPIO_MUX_7

static coba_telemetry_packet_t  s_tx_packet;
static coba_raw_stream_packet_t s_raw_stream_pkt;

static coba_system_config_t   *s_p_active_cfg = NULL;
static coba_kalman_t          *s_p_active_kalman = NULL;
static volatile bool           s_config_changed_flag = false;

/* Флаги и параметры потоковой передачи сырых отсчетов */
static volatile bool           s_raw_stream_enabled  = false;
static volatile uint8_t        s_stream_channel_sel  = 0x00; /* По умолчанию канал 0 (T1-R0) */
static volatile uint8_t        s_stream_decimation   = 1;
static volatile uint8_t        s_stream_rr_index     = 0;

/* Быстрая таблица CRC-16-CCITT (полином 0x1021) */
static const uint16_t s_crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBFF, 0xEBDE, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

static inline uint16_t coba_comm_calc_crc16(const uint8_t *data, uint32_t length) {
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc = (crc << 8) ^ s_crc16_table[((crc >> 8) ^ *data++) & 0xFF];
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
 * @brief Обработчик входящих пакетов UDP
 */
static void coba_comm_udp_rx_handler(const uint8_t *payload,
                                     uint16_t len,
                                     const uint8_t src_ip[4],
                                     uint16_t src_port) {
    (void)src_ip;
    (void)src_port;

    if (len < 4) {
        return;
    }

    uint16_t header = ((uint16_t)payload[1] << 8) | payload[0];
    if (header != COBA_CMD_HEADER_BYTE) {
        return;
    }

    uint8_t cmd_id = payload[2];

    /* Обработка команды включения/выбора канала потока сырых данных */
    if (cmd_id == COBA_CMD_ID_SET_RAW_STREAM && len >= sizeof(stream_cmd_packet_t)) {
        const stream_cmd_packet_t *stream_cmd = (const stream_cmd_packet_t *)payload;
        uint16_t calc_crc = coba_comm_calc_crc16(payload, sizeof(stream_cmd_packet_t) - sizeof(uint16_t));
        if (calc_crc == stream_cmd->crc16) {
            s_raw_stream_enabled = (stream_cmd->stream_enable != 0);
            s_stream_channel_sel = stream_cmd->channel_select;
            s_stream_decimation  = 1;

            stream_cmd_packet_t resp;
            resp.header         = COBA_CMD_HEADER_BYTE;
            resp.cmd_id         = COBA_CMD_ID_RAW_STREAM_RESP;
            resp.stream_enable  = s_raw_stream_enabled ? 1 : 0;
            resp.channel_select = s_stream_channel_sel;
            resp.decimation     = 1;
            resp.reserved       = 0;
            resp.crc16          = coba_comm_calc_crc16((const uint8_t *)&resp,
                                                       sizeof(stream_cmd_packet_t) - sizeof(uint16_t));
            coba_net_send_udp((const uint8_t *)&resp, sizeof(stream_cmd_packet_t));
        }
        return;
    }

    /* Обработка команд конфигурации */
    if (len < sizeof(coba_config_packet_t) || s_p_active_cfg == NULL) {
        return;
    }

    const coba_config_packet_t *cmd = (const coba_config_packet_t *)payload;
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

    coba_net_init();
    coba_net_set_udp_callback(coba_comm_udp_rx_handler);
}

bool coba_comm_poll(coba_system_config_t *sys_cfg, coba_kalman_t *kalman) {
    s_p_active_cfg = sys_cfg;
    s_p_active_kalman = kalman;
    s_config_changed_flag = false;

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

    /* Отправка UDP телеметрии (26 байт) */
    coba_net_send_udp((const uint8_t *)&s_tx_packet, sizeof(coba_telemetry_packet_t));

    /* Резервная передача по USART1 */
    const uint8_t *p_byte = (const uint8_t *)&s_tx_packet;
    for (uint32_t i = 0; i < sizeof(coba_telemetry_packet_t); i++) {
        while (usart_flag_get(COMM_USART, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(COMM_USART, p_byte[i]);
    }
}

bool coba_comm_is_raw_stream_enabled(void) {
    return s_raw_stream_enabled;
}

bool coba_comm_get_active_stream_channel(coba_emitter_id_t *out_emitter, uint8_t *out_channel) {
    if (!s_raw_stream_enabled) {
        return false;
    }

    uint8_t target_idx = s_stream_channel_sel;
    if (target_idx == COBA_STREAM_ALL_CHANNELS) {
        target_idx = s_stream_rr_index;
    }

    if (target_idx < 4) {
        *out_emitter = COBA_EMITTER_1;
        *out_channel = target_idx;
    } else {
        *out_emitter = COBA_EMITTER_2;
        *out_channel = target_idx - 4U;
    }

    return true;
}

void coba_comm_notify_frame_end(void) {
    if (s_stream_channel_sel == COBA_STREAM_ALL_CHANNELS) {
        s_stream_rr_index = (s_stream_rr_index + 1U) % 8U;
    }
}

void coba_comm_send_raw_channel(coba_emitter_id_t emitter,
                                uint8_t channel,
                                const int16_t *samples,
                                uint16_t frame_id) {
    if (!s_raw_stream_enabled) {
        return;
    }

    s_raw_stream_pkt.header        = COBA_RAW_HEADER_BYTE;
    s_raw_stream_pkt.frame_id      = frame_id;
    s_raw_stream_pkt.emitter       = (uint8_t)emitter;
    s_raw_stream_pkt.channel       = channel;
    s_raw_stream_pkt.total_samples = COBA_SAMPLES_PER_CHANNEL;

    /* Копирование всех 5000 отсчетов (10 000 байт) */
    memcpy(s_raw_stream_pkt.samples, samples, COBA_SAMPLES_PER_CHANNEL * sizeof(int16_t));

    /* Расчет CRC-16 для полного пакета (10 010 - 2 = 10 008 байт) */
    s_raw_stream_pkt.crc16 = coba_comm_calc_crc16((const uint8_t *)&s_raw_stream_pkt,
                                                  sizeof(coba_raw_stream_packet_t) - sizeof(uint16_t));

    /* Отправка полного пакета (10 010 байт): coba_net_send_udp нарежет его на цепочку из 7 IP-фреймов */
    coba_net_send_udp((const uint8_t *)&s_raw_stream_pkt, sizeof(coba_raw_stream_packet_t));
    coba_net_flush_tx();
}

void coba_comm_eth_systick_hook(void) {
    coba_net_systick_hook();
}

bool coba_comm_eth_is_linked(void) {
    return coba_net_is_linked();
}