/**
 * @file coba_gui.c
 * @brief Нативное приложение визуализации и управления системой C0BA (GTK+ 3 / Cairo / C99)
 * @details Принимает по UDP (порт 5000):
 *          - Телеметрию координат и угла датчика (0xAA55, 50 Гц)
 *          - Цельные оцифровки сигналов 5000 отсчетов / 10 010 байт (0xAA56)
 *          - Ответы конфигурации (0x55AA / 0x82)
 *          Отображает:
 *          - Осциллограф высокого разрешения выбранного канала с масштабной сеткой и шкалой времени (мкс)
 *          - 2D-карту положения ПЭП на калиброванной рамке рельса (Cairo)
 *          - Интерактивное управление каналом, масштабом, геометрией и фильтром Калмана
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <gtk/gtk.h>
#include <cairo.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEFAULT_MCU_IP             "192.168.1.50"
#define DEFAULT_UDP_PORT           5000
#define TOTAL_SAMPLES              5000

#define MAGIC_TELEM                0xAA55U
#define MAGIC_RAW                  0xAA56U
#define MAGIC_CMD                  0x55AAU

#define CMD_ID_SET_CONFIG          0x01
#define CMD_ID_GET_CONFIG          0x02
#define CMD_ID_RESET_FILTER        0x03
#define CMD_ID_SET_RAW_STREAM      0x04
#define CMD_ID_CONFIG_RESP         0x82
#define CMD_ID_STREAM_RESP         0x84

#define STREAM_ALL_CHANNELS        0xFFU

#pragma pack(push, 1)
typedef struct {
    uint16_t header;
    uint32_t timestamp_ms;
    float    pos_x_mm;
    float    pos_y_mm;
    float    yaw_rad;
    float    base_err_mm;
    uint8_t  status_flags;
    uint16_t crc16;
} telemetery_packet_t;

typedef struct {
    uint16_t header;
    uint8_t  cmd_id;
    uint8_t  status;
    float    frame_width_mm;
    float    frame_height_mm;
    float    base_distance_mm;
    float    tolerance_margin_mm;
    float    temperature_celsius;
    float    hardware_delay_us;
    float    sound_velocity_m_s;
    uint16_t crc16;
} config_packet_t;

typedef struct {
    uint16_t header;
    uint8_t  cmd_id;
    uint8_t  stream_enable;
    uint8_t  channel_select;
    uint8_t  decimation;
    uint16_t reserved;
    uint16_t crc16;
} stream_cmd_packet_t;

typedef struct {
    uint16_t header;                               /* 0xAA56 */
    uint16_t frame_id;                            /* Номер фрейма измерения */
    uint8_t  emitter;                             /* 0 = T1, 1 = T2 */
    uint8_t  channel;                             /* 0 = R0, 1 = R1, 2 = R2, 3 = R3 */
    uint16_t samples_count;                       /* 5000 отсчетов */
    int16_t  samples[TOTAL_SAMPLES];              /* 5000 отсчетов * 2 = 10 000 байт */
    uint16_t crc16;                               /* Контрольная сумма CRC-16 */
} raw_frame_packet_t;
#pragma pack(pop)

/* Быстрая таблица CRC-16-CCITT */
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

static inline uint16_t calc_crc16(const uint8_t *data, uint32_t length) {
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc = (crc << 8) ^ s_crc16_table[((crc >> 8) ^ *data++) & 0xFF];
    }
    return crc;
}

typedef struct {
    pthread_mutex_t mutex;
    int             sock_fd;
    struct sockaddr_in target_addr;
    volatile bool   running;

    /* Телеметрия */
    float           pos_x;
    float           pos_y;
    float           yaw_rad;
    float           base_err;
    uint32_t        timestamp;
    bool            is_valid;
    bool            telem_updated;

    /* Сырые сигналы: [излучатель 0..1][приемник 0..3][отсчеты 0..4999] */
    int16_t         raw_signals[2][4][TOTAL_SAMPLES];
    bool            raw_updated;
    uint32_t        raw_packets_count;

    /* Конфигурация */
    config_packet_t cfg;
    bool            cfg_updated;

    /* Выбранный канал и усиление */
    int             selected_channel; /* 0..7 или 8 (Все) */
    double          vertical_gain;    /* 1.0, 2.0, 5.0, 10.0, 20.0 */
} app_state_t;

static app_state_t g_state;

/* Виджеты интерфейса */
static GtkWidget *g_entry_ip = NULL;
static GtkWidget *g_lbl_status = NULL;
static GtkWidget *g_lbl_x = NULL;
static GtkWidget *g_lbl_y = NULL;
static GtkWidget *g_lbl_yaw = NULL;
static GtkWidget *g_lbl_base_err = NULL;
static GtkWidget *g_da_scope = NULL;
static GtkWidget *g_da_map = NULL;
static GtkWidget *g_chk_stream = NULL;
static GtkWidget *g_combo_channel = NULL;
static GtkWidget *g_combo_gain = NULL;

static GtkWidget *g_ent_fw = NULL;
static GtkWidget *g_ent_fh = NULL;
static GtkWidget *g_ent_base = NULL;
static GtkWidget *g_ent_tol = NULL;
static GtkWidget *g_ent_temp = NULL;
static GtkWidget *g_ent_delay = NULL;

static void send_udp_packet(const void *buf, size_t len) {
    pthread_mutex_lock(&g_state.mutex);
    if (g_state.sock_fd >= 0) {
        sendto(g_state.sock_fd, buf, len, 0,
               (struct sockaddr *)&g_state.target_addr, sizeof(g_state.target_addr));
    }
    pthread_mutex_unlock(&g_state.mutex);
}

static void send_stream_control(bool enable, uint8_t channel_sel) {
    stream_cmd_packet_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.header         = MAGIC_CMD;
    cmd.cmd_id         = CMD_ID_SET_RAW_STREAM;
    cmd.stream_enable  = enable ? 1 : 0;
    cmd.channel_select = channel_sel;
    cmd.decimation     = 1; /* Полная частота 1 МГц */
    cmd.crc16          = calc_crc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(uint16_t));
    send_udp_packet(&cmd, sizeof(cmd));
}

static void send_get_config(void) {
    config_packet_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.header = MAGIC_CMD;
    cmd.cmd_id = CMD_ID_GET_CONFIG;
    cmd.crc16  = calc_crc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(uint16_t));
    send_udp_packet(&cmd, sizeof(cmd));
}

static void send_reset_filter(void) {
    config_packet_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.header = MAGIC_CMD;
    cmd.cmd_id = CMD_ID_RESET_FILTER;
    cmd.crc16  = calc_crc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(uint16_t));
    send_udp_packet(&cmd, sizeof(cmd));
}

static void send_set_config(float fw, float fh, float base, float tol, float temp, float delay) {
    config_packet_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.header              = MAGIC_CMD;
    cmd.cmd_id              = CMD_ID_SET_CONFIG;
    cmd.frame_width_mm      = fw;
    cmd.frame_height_mm     = fh;
    cmd.base_distance_mm    = base;
    cmd.tolerance_margin_mm = tol;
    cmd.temperature_celsius = temp;
    cmd.hardware_delay_us   = delay;
    cmd.crc16               = calc_crc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(uint16_t));
    send_udp_packet(&cmd, sizeof(cmd));
}

/* Фоновый сетевой поток */
static void *network_thread_proc(void *arg) {
    (void)arg;
    static uint8_t rx_buf[65536]; /* Буфер для приема цельной реассемблированной датаграммы */

    while (g_state.running) {
        ssize_t n = recvfrom(g_state.sock_fd, rx_buf, sizeof(rx_buf), 0, NULL, NULL);
        if (n < 4) {
            continue;
        }

        uint16_t header = (uint16_t)rx_buf[0] | ((uint16_t)rx_buf[1] << 8);

        /* 1. Пакет телеметрии (0xAA55, 26 байт) */
        if (header == MAGIC_TELEM && (size_t)n == sizeof(telemetery_packet_t)) {
            const telemetery_packet_t *telem = (const telemetery_packet_t *)rx_buf;
            uint16_t crc = calc_crc16(rx_buf, sizeof(telemetery_packet_t) - sizeof(uint16_t));
            if (crc == telem->crc16) {
                pthread_mutex_lock(&g_state.mutex);
                g_state.pos_x         = telem->pos_x_mm;
                g_state.pos_y         = telem->pos_y_mm;
                g_state.yaw_rad       = telem->yaw_rad;
                g_state.base_err      = telem->base_err_mm;
                g_state.timestamp     = telem->timestamp_ms;
                g_state.is_valid      = (telem->status_flags & 0x01) != 0;
                g_state.telem_updated = true;
                pthread_mutex_unlock(&g_state.mutex);
            }
        }
        /* 2. Полный кадр оцифровки канала (0xAA56, 10 010 байт, собранный ОС из IP-фрагментов) */
        else if (header == MAGIC_RAW && (size_t)n == sizeof(raw_frame_packet_t)) {
            const raw_frame_packet_t *raw = (const raw_frame_packet_t *)rx_buf;
            uint16_t calc_crc = calc_crc16(rx_buf, sizeof(raw_frame_packet_t) - sizeof(uint16_t));

            if (calc_crc == raw->crc16) {
                uint8_t em = raw->emitter;
                uint8_t ch = raw->channel;

                if (em < 2 && ch < 4 && raw->samples_count == TOTAL_SAMPLES) {
                    pthread_mutex_lock(&g_state.mutex);
                    memcpy(&g_state.raw_signals[em][ch][0], raw->samples, TOTAL_SAMPLES * sizeof(int16_t));
                    g_state.raw_packets_count++;
                    g_state.raw_updated = true;
                    pthread_mutex_unlock(&g_state.mutex);
                }
            }
        }
        /* 3. Ответы на команды управления (0x55AA) */
        else if (header == MAGIC_CMD && (size_t)n >= sizeof(config_packet_t)) {
            const config_packet_t *cfg = (const config_packet_t *)rx_buf;
            uint16_t crc = calc_crc16(rx_buf, sizeof(config_packet_t) - sizeof(uint16_t));
            if (crc == cfg->crc16 && cfg->cmd_id == CMD_ID_CONFIG_RESP) {
                pthread_mutex_lock(&g_state.mutex);
                g_state.cfg = *cfg;
                g_state.cfg_updated = true;
                pthread_mutex_unlock(&g_state.mutex);
            }
        }
    }
    return NULL;
}

/* Отрисовка осциллографа высокого разрешения с помощью Cairo */
static gboolean on_scope_draw(GtkWidget *widget, cairo_t *cr, gpointer user_data) {
    (void)user_data;
    GtkAllocation alloc;
    gtk_widget_get_allocation(widget, &alloc);

    int w = alloc.width;
    int h = alloc.height;

    /* Фон экрана осциллографа */
    cairo_set_source_rgb(cr, 0.05, 0.06, 0.08);
    cairo_paint(cr);

    if (h < 100 || w < 200) {
        return FALSE;
    }

    pthread_mutex_lock(&g_state.mutex);
    int sel_ch = g_state.selected_channel;
    double gain = g_state.vertical_gain;
    int16_t local_sig[2][4][TOTAL_SAMPLES];
    memcpy(local_sig, g_state.raw_signals, sizeof(local_sig));
    pthread_mutex_unlock(&g_state.mutex);

    double x_left = 60.0;
    double x_right = w - 20.0;
    double plot_w = x_right - x_left;

    /* Режим 1: Отображение одного выбранного канала на весь экран (5000 точек / 5000 мкс) */
    if (sel_ch >= 0 && sel_ch < 8) {
        int em = sel_ch / 4;
        int ch = sel_ch % 4;

        double y_top = 30.0;
        double y_bottom = h - 35.0;
        double y_mid = (y_top + y_bottom) * 0.5;
        double plot_h = y_bottom - y_top;

        /* Сетка времени (шаг 500 мкс) */
        cairo_set_source_rgba(cr, 0.20, 0.24, 0.30, 0.8);
        cairo_set_line_width(cr, 1.0);

        for (int t_us = 0; t_us <= 5000; t_us += 500) {
            double px = x_left + ((double)t_us / 5000.0) * plot_w;
            cairo_move_to(cr, px, y_top);
            cairo_line_to(cr, px, y_bottom);

            char buf[16];
            snprintf(buf, sizeof(buf), "%d", t_us);
            cairo_set_font_size(cr, 10.0);
            cairo_move_to(cr, px - 12.0, y_bottom + 16.0);
            cairo_show_text(cr, buf);
        }
        cairo_stroke(cr);

        /* Сетка амплитуды */
        cairo_set_source_rgba(cr, 0.20, 0.24, 0.30, 0.8);
        for (double a = -2000; a <= 2000; a += 1000) {
            double py = y_mid - (a * gain / 2048.0) * (plot_h * 0.45);
            if (py >= y_top && py <= y_bottom) {
                cairo_move_to(cr, x_left, py);
                cairo_line_to(cr, x_right, py);

                char buf[16];
                snprintf(buf, sizeof(buf), "%d", (int)a);
                cairo_set_font_size(cr, 10.0);
                cairo_move_to(cr, 5.0, py + 4.0);
                cairo_show_text(cr, buf);
            }
        }
        cairo_stroke(cr);

        /* Нулевая центральная линия */
        cairo_set_source_rgba(cr, 0.40, 0.45, 0.55, 0.9);
        cairo_move_to(cr, x_left, y_mid);
        cairo_line_to(cr, x_right, y_mid);
        cairo_stroke(cr);

        /* Рамка экрана */
        cairo_set_source_rgba(cr, 0.50, 0.55, 0.65, 0.9);
        cairo_set_line_width(cr, 1.5);
        cairo_rectangle(cr, x_left, y_top, plot_w, plot_h);
        cairo_stroke(cr);

        /* Заголовок канала */
        const char *names[8] = {
            "T1 -> R0 (PA0)", "T1 -> R1 (PC0)", "T1 -> R2 (PC2)", "T1 -> R3 (PC3)",
            "T2 -> R0 (PA0)", "T2 -> R1 (PC0)", "T2 -> R2 (PC2)", "T2 -> R3 (PC3)"
        };
        cairo_set_source_rgb(cr, 0.3, 0.9, 0.4);
        cairo_select_font_face(cr, "Monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
        cairo_set_font_size(cr, 13.0);
        cairo_move_to(cr, x_left + 10.0, y_top + 18.0);
        cairo_show_text(cr, names[sel_ch]);

        /* Осциллограмма сигнала */
        if (em == 0) {
            cairo_set_source_rgba(cr, 0.20, 0.70, 1.00, 1.0); /* Синий цвет для T1 */
        } else {
            cairo_set_source_rgba(cr, 1.00, 0.40, 0.20, 1.0); /* Оранжево-красный для T2 */
        }
        cairo_set_line_width(cr, 1.3);

        double y_scale = (plot_h * 0.45) / 2048.0 * gain;
        cairo_move_to(cr, x_left, y_mid - local_sig[em][ch][0] * y_scale);
        for (int i = 1; i < TOTAL_SAMPLES; i++) {
            double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
            double py = y_mid - local_sig[em][ch][i] * y_scale;
            cairo_line_to(cr, px, py);
        }
        cairo_stroke(cr);
    }
    /* Режим 2: Отображение 4 каналов R0..R3 синхронно (T1 синий, T2 красный) */
    else {
        int num_channels = 4;
        double ch_h = (double)(h - 25.0) / num_channels;
        const char *ch_names[4] = {"R0 (PA0)", "R1 (PC0)", "R2 (PC2)", "R3 (PC3)"};

        for (int ch = 0; ch < num_channels; ch++) {
            double y_top = ch * ch_h;
            double y_mid = y_top + ch_h * 0.5;

            cairo_set_source_rgba(cr, 0.25, 0.28, 0.35, 0.6);
            cairo_set_line_width(cr, 1.0);
            cairo_move_to(cr, 0, y_top);
            cairo_line_to(cr, w, y_top);
            cairo_stroke(cr);

            cairo_set_source_rgba(cr, 0.18, 0.20, 0.25, 0.8);
            cairo_move_to(cr, x_left, y_mid);
            cairo_line_to(cr, x_right, y_mid);
            cairo_stroke(cr);

            cairo_set_source_rgb(cr, 0.75, 0.80, 0.90);
            cairo_select_font_face(cr, "Monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
            cairo_set_font_size(cr, 11.0);
            cairo_move_to(cr, 5, y_mid + 4.0);
            cairo_show_text(cr, ch_names[ch]);

            double y_scale = (ch_h * 0.42) / 2048.0 * gain;

            /* T1 (синий) */
            cairo_set_source_rgba(cr, 0.20, 0.65, 1.00, 0.9);
            cairo_set_line_width(cr, 1.2);
            cairo_move_to(cr, x_left, y_mid - local_sig[0][ch][0] * y_scale);
            for (int i = 1; i < TOTAL_SAMPLES; i += 2) {
                double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
                double py = y_mid - local_sig[0][ch][i] * y_scale;
                cairo_line_to(cr, px, py);
            }
            cairo_stroke(cr);

            /* T2 (красный) */
            cairo_set_source_rgba(cr, 1.00, 0.35, 0.25, 0.85);
            cairo_move_to(cr, x_left, y_mid - local_sig[1][ch][0] * y_scale);
            for (int i = 1; i < TOTAL_SAMPLES; i += 2) {
                double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
                double py = y_mid - local_sig[1][ch][i] * y_scale;
                cairo_line_to(cr, px, py);
            }
            cairo_stroke(cr);
        }
    }

    return FALSE;
}

/* Отрисовка 2D-карты положения датчика на рамке рельса с помощью Cairo */
static gboolean on_map_draw(GtkWidget *widget, cairo_t *cr, gpointer user_data) {
    (void)user_data;
    GtkAllocation alloc;
    gtk_widget_get_allocation(widget, &alloc);

    int w = alloc.width;
    int h = alloc.height;

    cairo_set_source_rgb(cr, 0.10, 0.11, 0.14);
    cairo_paint(cr);

    double frame_w_mm = 120.0;
    double frame_h_mm = 200.0;

    double margin = 35.0;
    double scale_x = (w - 2.0 * margin) / (frame_w_mm + 20.0);
    double scale_y = (h - 2.0 * margin) / (frame_h_mm + 20.0);
    double scale = (scale_x < scale_y) ? scale_x : scale_y;

    double ox = margin + 10.0 * scale;
    double oy = h - margin - 10.0 * scale;

    /* Координатные оси и сетка */
    cairo_set_source_rgba(cr, 0.3, 0.35, 0.45, 0.6);
    cairo_set_line_width(cr, 1.0);

    for (double x = 0; x <= frame_w_mm; x += 30.0) {
        cairo_move_to(cr, ox + x * scale, oy);
        cairo_line_to(cr, ox + x * scale, oy - frame_h_mm * scale);
    }
    for (double y = 0; y <= frame_h_mm; y += 40.0) {
        cairo_move_to(cr, ox, oy - y * scale);
        cairo_line_to(cr, ox + frame_w_mm * scale, oy - y * scale);
    }
    cairo_stroke(cr);

    /* Калиброванная рамка */
    cairo_set_source_rgb(cr, 0.85, 0.85, 0.90);
    cairo_set_line_width(cr, 2.5);
    cairo_rectangle(cr, ox, oy - frame_h_mm * scale, frame_w_mm * scale, frame_h_mm * scale);
    cairo_stroke(cr);

    /* Маркеры приемников R0..R3 */
    double rx_pts[4][2] = {
        {0, 0}, {frame_w_mm, 0}, {frame_w_mm, frame_h_mm}, {0, frame_h_mm}
    };
    const char *rx_lbl[4] = {"R0", "R1", "R2", "R3"};

    cairo_set_font_size(cr, 11.0);
    for (int i = 0; i < 4; i++) {
        double px = ox + rx_pts[i][0] * scale;
        double py = oy - rx_pts[i][1] * scale;

        cairo_set_source_rgb(cr, 0.2, 0.8, 0.3);
        cairo_arc(cr, px, py, 6.0, 0, 2.0 * M_PI);
        cairo_fill(cr);

        cairo_set_source_rgb(cr, 0.9, 0.9, 0.9);
        cairo_move_to(cr, px + 8.0, py - 4.0);
        cairo_show_text(cr, rx_lbl[i]);
    }

    /* Отрисовка текущей позиции датчика и угла ориентации */
    pthread_mutex_lock(&g_state.mutex);
    float px = g_state.pos_x;
    float py = g_state.pos_y;
    float yaw = g_state.yaw_rad;
    bool valid = g_state.is_valid;
    pthread_mutex_unlock(&g_state.mutex);

    double probe_x = ox + px * scale;
    double probe_y = oy - py * scale;

    if (valid) {
        cairo_set_source_rgb(cr, 1.0, 0.2, 0.2);
    } else {
        cairo_set_source_rgb(cr, 0.5, 0.5, 0.5);
    }

    double half_base = 17.5 * scale;
    double dx = cos(yaw) * half_base;
    double dy = sin(yaw) * half_base;

    cairo_set_line_width(cr, 3.5);
    cairo_move_to(cr, probe_x - dx, probe_y + dy);
    cairo_line_to(cr, probe_x + dx, probe_y - dy);
    cairo_stroke(cr);

    cairo_arc(cr, probe_x, probe_y, 7.0, 0, 2.0 * M_PI);
    cairo_fill(cr);

    cairo_set_source_rgb(cr, 1.0, 0.9, 0.2);
    cairo_arc(cr, probe_x - dx, probe_y + dy, 4.0, 0, 2.0 * M_PI);
    cairo_fill(cr);
    cairo_arc(cr, probe_x + dx, probe_y - dy, 4.0, 0, 2.0 * M_PI);
    cairo_fill(cr);

    return FALSE;
}

/* Периодический таймер обновления интерфейса (40 Гц) */
static gboolean on_gui_timer(gpointer user_data) {
    (void)user_data;

    pthread_mutex_lock(&g_state.mutex);
    bool telem_up = g_state.telem_updated;
    float x = g_state.pos_x;
    float y = g_state.pos_y;
    float yaw = g_state.yaw_rad;
    float b_err = g_state.base_err;
    uint32_t ts = g_state.timestamp;
    bool valid = g_state.is_valid;
    g_state.telem_updated = false;

    bool raw_up = g_state.raw_updated;
    uint32_t raw_pkts = g_state.raw_packets_count;
    g_state.raw_updated = false;

    bool cfg_up = g_state.cfg_updated;
    config_packet_t cfg = g_state.cfg;
    g_state.cfg_updated = false;
    pthread_mutex_unlock(&g_state.mutex);

    if (telem_up) {
        char buf[64];
        snprintf(buf, sizeof(buf), "X: %.2f мм", x);
        gtk_label_set_text(GTK_LABEL(g_lbl_x), buf);

        snprintf(buf, sizeof(buf), "Y: %.2f мм", y);
        gtk_label_set_text(GTK_LABEL(g_lbl_y), buf);

        snprintf(buf, sizeof(buf), "Yaw: %.1f°", yaw * 180.0f / (float)M_PI);
        gtk_label_set_text(GTK_LABEL(g_lbl_yaw), buf);

        snprintf(buf, sizeof(buf), "Невязка базы: %.2f мм", b_err);
        gtk_label_set_text(GTK_LABEL(g_lbl_base_err), buf);

        snprintf(buf, sizeof(buf), "Связь: OK | Кадр: %s | T: %u мс | Кадров АЦП: %u",
                 valid ? "ВАЛИДЕН" : "ОШИБКА", ts, raw_pkts);
        gtk_label_set_text(GTK_LABEL(g_lbl_status), buf);

        gtk_widget_queue_draw(g_da_map);
    }

    if (raw_up) {
        gtk_widget_queue_draw(g_da_scope);
    }

    if (cfg_up) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.1f", cfg.frame_width_mm);
        gtk_entry_set_text(GTK_ENTRY(g_ent_fw), buf);

        snprintf(buf, sizeof(buf), "%.1f", cfg.frame_height_mm);
        gtk_entry_set_text(GTK_ENTRY(g_ent_fh), buf);

        snprintf(buf, sizeof(buf), "%.2f", cfg.base_distance_mm);
        gtk_entry_set_text(GTK_ENTRY(g_ent_base), buf);

        snprintf(buf, sizeof(buf), "%.2f", cfg.tolerance_margin_mm);
        gtk_entry_set_text(GTK_ENTRY(g_ent_tol), buf);

        snprintf(buf, sizeof(buf), "%.1f", cfg.temperature_celsius);
        gtk_entry_set_text(GTK_ENTRY(g_ent_temp), buf);

        snprintf(buf, sizeof(buf), "%.2f", cfg.hardware_delay_us);
        gtk_entry_set_text(GTK_ENTRY(g_ent_delay), buf);
    }

    return G_SOURCE_CONTINUE;
}

/* Обработчики элементов интерфейса */
static void on_btn_apply_ip(GtkButton *btn, gpointer user_data) {
    (void)btn;
    (void)user_data;
    const char *ip_str = gtk_entry_get_text(GTK_ENTRY(g_entry_ip));
    pthread_mutex_lock(&g_state.mutex);
    inet_pton(AF_INET, ip_str, &g_state.target_addr.sin_addr);
    pthread_mutex_unlock(&g_state.mutex);
}

static void on_stream_params_changed(void) {
    gboolean active = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_stream));
    int combo_idx = gtk_combo_box_get_active(GTK_COMBO_BOX(g_combo_channel));

    uint8_t ch_sel = (combo_idx >= 8) ? STREAM_ALL_CHANNELS : (uint8_t)combo_idx;

    pthread_mutex_lock(&g_state.mutex);
    g_state.selected_channel = combo_idx;
    pthread_mutex_unlock(&g_state.mutex);

    send_stream_control(active, ch_sel);
    gtk_widget_queue_draw(g_da_scope);
}

static void on_stream_toggled(GtkToggleButton *btn, gpointer user_data) {
    (void)btn;
    (void)user_data;
    on_stream_params_changed();
}

static void on_channel_changed(GtkComboBox *combo, gpointer user_data) {
    (void)combo;
    (void)user_data;
    on_stream_params_changed();
}

static void on_gain_changed(GtkComboBox *combo, gpointer user_data) {
    (void)user_data;
    int idx = gtk_combo_box_get_active(combo);
    double gains[] = {1.0, 2.0, 5.0, 10.0, 20.0};
    if (idx >= 0 && idx < 5) {
        pthread_mutex_lock(&g_state.mutex);
        g_state.vertical_gain = gains[idx];
        pthread_mutex_unlock(&g_state.mutex);
        gtk_widget_queue_draw(g_da_scope);
    }
}

static void on_btn_get_config(GtkButton *btn, gpointer user_data) {
    (void)btn;
    (void)user_data;
    send_get_config();
}

static void on_btn_reset_filter(GtkButton *btn, gpointer user_data) {
    (void)btn;
    (void)user_data;
    send_reset_filter();
}

static void on_btn_set_config(GtkButton *btn, gpointer user_data) {
    (void)btn;
    (void)user_data;
    float fw    = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_fw)));
    float fh    = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_fh)));
    float base  = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_base)));
    float tol   = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_tol)));
    float temp  = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_temp)));
    float delay = atof(gtk_entry_get_text(GTK_ENTRY(g_ent_delay)));
    send_set_config(fw, fh, base, tol, temp, delay);
}

int main(int argc, char *argv[]) {
    gtk_init(&argc, &argv);

    memset(&g_state, 0, sizeof(g_state));
    pthread_mutex_init(&g_state.mutex, NULL);
    g_state.running = true;
    g_state.selected_channel = 0; /* T1-R0 */
    g_state.vertical_gain    = 1.0;

    /* Создание сокета UDP */
    g_state.sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_state.sock_fd < 0) {
        perror("socket");
        return 1;
    }

    int reuse = 1;
    setsockopt(g_state.sock_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    /* Увеличение буфера сокета для приема цельных больших датаграмм */
    int rcvbuf = 256 * 1024;
    setsockopt(g_state.sock_fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family      = AF_INET;
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    bind_addr.sin_port        = htons(DEFAULT_UDP_PORT);

    if (bind(g_state.sock_fd, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        perror("bind");
    }

    g_state.target_addr.sin_family = AF_INET;
    g_state.target_addr.sin_port   = htons(DEFAULT_UDP_PORT);
    inet_pton(AF_INET, DEFAULT_MCU_IP, &g_state.target_addr.sin_addr);

    /* Запуск фонового сетевого потока */
    pthread_t net_thread;
    pthread_create(&net_thread, NULL, network_thread_proc, NULL);

    /* Создание окна GTK */
    GtkWidget *window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(window), "C0BA - Акустическое позиционирование ПЭП 2.5 МГц (GTK+ 3)");
    gtk_window_set_default_size(GTK_WINDOW(window), 1420, 860);
    g_signal_connect(window, "destroy", G_CALLBACK(gtk_main_quit), NULL);

    GtkWidget *vbox_main = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
    gtk_container_add(GTK_CONTAINER(window), vbox_main);

    /* Верхняя панель управления сетью и потоком */
    GtkWidget *top_bar = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_container_set_border_width(GTK_CONTAINER(top_bar), 6);
    gtk_box_pack_start(GTK_BOX(vbox_main), top_bar, FALSE, FALSE, 0);

    gtk_box_pack_start(GTK_BOX(top_bar), gtk_label_new("IP контроллера:"), FALSE, FALSE, 0);
    g_entry_ip = gtk_entry_new();
    gtk_entry_set_text(GTK_ENTRY(g_entry_ip), DEFAULT_MCU_IP);
    gtk_box_pack_start(GTK_BOX(top_bar), g_entry_ip, FALSE, FALSE, 0);

    GtkWidget *btn_ip = gtk_button_new_with_label("Применить IP");
    g_signal_connect(btn_ip, "clicked", G_CALLBACK(on_btn_apply_ip), NULL);
    gtk_box_pack_start(GTK_BOX(top_bar), btn_ip, FALSE, FALSE, 0);

    g_chk_stream = gtk_check_button_new_with_label("Поток сырых данных АЦП (1 МГц)");
    g_signal_connect(g_chk_stream, "toggled", G_CALLBACK(on_stream_toggled), NULL);
    gtk_box_pack_start(GTK_BOX(top_bar), g_chk_stream, FALSE, FALSE, 10);

    gtk_box_pack_start(GTK_BOX(top_bar), gtk_label_new("Канал:"), FALSE, FALSE, 0);
    g_combo_channel = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T1 -> R0 (PA0)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T1 -> R1 (PC0)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T1 -> R2 (PC2)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T1 -> R3 (PC3)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T2 -> R0 (PA0)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T2 -> R1 (PC0)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T2 -> R2 (PC2)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "T2 -> R3 (PC3)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_channel), "Все 4 канала");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_channel), 0);
    g_signal_connect(g_combo_channel, "changed", G_CALLBACK(on_channel_changed), NULL);
    gtk_box_pack_start(GTK_BOX(top_bar), g_combo_channel, FALSE, FALSE, 0);

    gtk_box_pack_start(GTK_BOX(top_bar), gtk_label_new("Усиление:"), FALSE, FALSE, 0);
    g_combo_gain = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_gain), "1x");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_gain), "2x");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_gain), "5x");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_gain), "10x");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_gain), "20x");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_gain), 0);
    g_signal_connect(g_combo_gain, "changed", G_CALLBACK(on_gain_changed), NULL);
    gtk_box_pack_start(GTK_BOX(top_bar), g_combo_gain, FALSE, FALSE, 0);

    g_lbl_status = gtk_label_new("Статус: Ожидание связи...");
    gtk_box_pack_end(GTK_BOX(top_bar), g_lbl_status, FALSE, FALSE, 10);

    /* Основная область */
    GtkWidget *paned = gtk_paned_new(GTK_ORIENTATION_HORIZONTAL);
    gtk_box_pack_start(GTK_BOX(vbox_main), paned, TRUE, TRUE, 0);

    /* Осциллограф слева */
    GtkWidget *frame_scope = gtk_frame_new("Осциллограмма ультразвукового канала (40 кГц, 5000 отсчетов / 5 мс)");
    gtk_paned_pack1(GTK_PANED(paned), frame_scope, TRUE, FALSE);

    g_da_scope = gtk_drawing_area_new();
    gtk_widget_set_size_request(g_da_scope, 760, 620);
    g_signal_connect(g_da_scope, "draw", G_CALLBACK(on_scope_draw), NULL);
    gtk_container_add(GTK_CONTAINER(frame_scope), g_da_scope);

    /* 2D Карта и управление справа */
    GtkWidget *vbox_right = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
    gtk_paned_pack2(GTK_PANED(paned), vbox_right, FALSE, FALSE);

    GtkWidget *frame_map = gtk_frame_new("2D Положение датчика на рамке рельса (X, Y)");
    gtk_box_pack_start(GTK_BOX(vbox_right), frame_map, TRUE, TRUE, 0);

    g_da_map = gtk_drawing_area_new();
    gtk_widget_set_size_request(g_da_map, 440, 360);
    g_signal_connect(g_da_map, "draw", G_CALLBACK(on_map_draw), NULL);
    gtk_container_add(GTK_CONTAINER(frame_map), g_da_map);

    /* Цифровые координаты */
    GtkWidget *frame_telem = gtk_frame_new("Текущие координаты и ориентация");
    gtk_box_pack_start(GTK_BOX(vbox_right), frame_telem, FALSE, FALSE, 0);

    GtkWidget *grid_telem = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(grid_telem), 4);
    gtk_grid_set_column_spacing(GTK_GRID(grid_telem), 16);
    gtk_container_set_border_width(GTK_CONTAINER(grid_telem), 8);
    gtk_container_add(GTK_CONTAINER(frame_telem), grid_telem);

    g_lbl_x = gtk_label_new("X: 0.00 мм");
    g_lbl_y = gtk_label_new("Y: 0.00 мм");
    g_lbl_yaw = gtk_label_new("Yaw: 0.0°");
    g_lbl_base_err = gtk_label_new("Невязка базы: 0.00 мм");

    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_x, 0, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_y, 1, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_yaw, 0, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_base_err, 1, 1, 1, 1);

    /* Блок калибровки */
    GtkWidget *frame_cfg = gtk_frame_new("Калибровочные параметры");
    gtk_box_pack_start(GTK_BOX(vbox_right), frame_cfg, FALSE, FALSE, 0);

    GtkWidget *grid_cfg = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(grid_cfg), 4);
    gtk_grid_set_column_spacing(GTK_GRID(grid_cfg), 8);
    gtk_container_set_border_width(GTK_CONTAINER(grid_cfg), 8);
    gtk_container_add(GTK_CONTAINER(frame_cfg), grid_cfg);

    g_ent_fw    = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_fw), "120.0");
    g_ent_fh    = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_fh), "200.0");
    g_ent_base  = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_base), "35.0");
    g_ent_tol   = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_tol), "2.5");
    g_ent_temp  = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_temp), "20.0");
    g_ent_delay = gtk_entry_new(); gtk_entry_set_text(GTK_ENTRY(g_ent_delay), "24.5");

    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("Ширина рамки, мм:"), 0, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_fw, 1, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("Высота рамки, мм:"), 2, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_fh, 3, 0, 1, 1);

    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("База T1-T2, мм:"), 0, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_base, 1, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("Допуск базы, мм:"), 2, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_tol, 3, 1, 1, 1);

    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("Температура, °C:"), 0, 2, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_temp, 1, 2, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), gtk_label_new("Задержка, мкс:"), 2, 2, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_cfg), g_ent_delay, 3, 2, 1, 1);

    GtkWidget *btn_box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 6);
    gtk_box_pack_start(GTK_BOX(vbox_right), btn_box, FALSE, FALSE, 4);

    GtkWidget *btn_get = gtk_button_new_with_label("Запросить параметры");
    g_signal_connect(btn_get, "clicked", G_CALLBACK(on_btn_get_config), NULL);
    gtk_box_pack_start(GTK_BOX(btn_box), btn_get, TRUE, TRUE, 0);

    GtkWidget *btn_set = gtk_button_new_with_label("Записать параметры");
    g_signal_connect(btn_set, "clicked", G_CALLBACK(on_btn_set_config), NULL);
    gtk_box_pack_start(GTK_BOX(btn_box), btn_set, TRUE, TRUE, 0);

    GtkWidget *btn_rst = gtk_button_new_with_label("Сброс фильтра");
    g_signal_connect(btn_rst, "clicked", G_CALLBACK(on_btn_reset_filter), NULL);
    gtk_box_pack_start(GTK_BOX(btn_box), btn_rst, TRUE, TRUE, 0);

    /* Таймер перерисовки GUI с шагом 25 мс (40 Гц) */
    g_timeout_add(25, on_gui_timer, NULL);

    gtk_widget_show_all(window);
    gtk_main();

    /* Завершение работы */
    g_state.running = false;
    close(g_state.sock_fd);
    pthread_join(net_thread, NULL);
    pthread_mutex_destroy(&g_state.mutex);

    return 0;
}