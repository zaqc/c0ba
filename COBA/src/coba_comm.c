#include "coba_comm.h"
#include <string.h>

#define COMM_USART              USART1
#define COMM_USART_CRM          CRM_USART1_PERIPH_CLOCK
#define COMM_GPIO_PORT          GPIOA
#define COMM_GPIO_CRM           CRM_GPIOA_PERIPH_CLOCK
#define COMM_TX_PIN             GPIO_PINS_9
#define COMM_TX_PIN_SOURCE      GPIO_PINS_SOURCE9
#define COMM_TX_MUX             GPIO_MUX_7

static coba_telemetry_packet_t s_tx_packet;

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

void coba_comm_init(void) {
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

    /* Инициализация USART 115200 8N1 */
    usart_init(COMM_USART, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_parity_selection_config(COMM_USART, USART_PARITY_NONE);
    usart_transmitter_enable(COMM_USART, TRUE);
    usart_enable(COMM_USART, TRUE);
}

void coba_comm_send_telemetry(const coba_pose_solution_t *pose, uint32_t timestamp_ms) {
    s_tx_packet.header       = COBA_COMM_HEADER_BYTE;
    s_tx_packet.timestamp_ms = timestamp_ms;
    s_tx_packet.pos_x_mm     = pose->center_pos.x;
    s_tx_packet.pos_y_mm     = pose->center_pos.y;
    s_tx_packet.yaw_rad      = pose->yaw_angle;
    s_tx_packet.base_err_mm  = pose->base_error;
    s_tx_packet.status_flags = pose->frame_valid ? 0x01 : 0x00;

    /* Расчет контрольной суммы по телу пакета */
    s_tx_packet.crc16 = coba_comm_calc_crc16((const uint8_t *)&s_tx_packet,
                                            sizeof(coba_telemetry_packet_t) - sizeof(uint16_t));

    const uint8_t *p_byte = (const uint8_t *)&s_tx_packet;
    for (uint32_t i = 0; i < sizeof(coba_telemetry_packet_t); i++) {
        while (usart_flag_get(COMM_USART, USART_TDBE_FLAG) == RESET);
        usart_data_transmit(COMM_USART, p_byte[i]);
    }
}