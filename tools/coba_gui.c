/**
 * @file coba_gui.c
 * @brief Нативное приложение визуализации и управления системой C0BA (GTK+ 3 / Cairo / C99)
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

#include "coba_dsp.h"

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
    uint16_t header;
    uint16_t frame_id;
    uint8_t  emitter;
    uint8_t  channel;
    uint16_t total_samples;
    int16_t  samples[TOTAL_SAMPLES];
    uint16_t crc16;
} raw_stream_packet_t;

typedef struct {
    uint16_t header;
    uint16_t frame_id;
    uint8_t  emitter;
    uint8_t  channel;
    uint16_t chunk_index;
    uint16_t total_chunks;
    uint16_t sample_offset;
    uint16_t samples_count;
    int16_t  samples[700];
} raw_chunk_packet_t;
#pragma pack(pop)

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
    pthread_mutex_t   mutex;
    int               sock_fd;
    struct sockaddr_in target_addr;
    volatile bool     running;

    float             pos_x;
    float             pos_y;
    float             yaw_rad;
    float             base_err;
    uint32_t          timestamp;
    bool              is_valid;
    bool              telem_updated;

    int16_t           raw_signals[2][4][TOTAL_SAMPLES];
    bool              raw_updated;

    uint32_t          rx_total_packets;
    uint32_t          rx_telem_packets;
    uint32_t          rx_raw_packets;
    uint32_t          rx_cfg_packets;
    uint32_t          err_crc_packets;
    uint32_t          err_hdr_packets;

    bool              last_crc_ok;
    bool              last_hdr_ok;

    config_packet_t   cfg;
    bool              cfg_updated;

    int               selected_channel;
    double            vertical_gain;
    bool              show_raw;
    bool              show_filtered;
    bool              show_envelope;
    bool              show_marker;

    coba_dsp_config_t dsp_cfg;
} app_state_t;

static app_state_t g_state;

/* Виджеты GUI */
static GtkWidget *g_entry_ip = NULL;
static GtkWidget *g_lbl_status = NULL;
static GtkWidget *g_lbl_net_stats = NULL;
static GtkWidget *g_lbl_x = NULL;
static GtkWidget *g_lbl_y = NULL;
static GtkWidget *g_lbl_yaw = NULL;
static GtkWidget *g_lbl_base_err = NULL;
static GtkWidget *g_lbl_acoustic_status = NULL;
static GtkWidget *g_da_scope = NULL;
static GtkWidget *g_da_map = NULL;
static GtkWidget *g_chk_stream = NULL;
static GtkWidget *g_combo_channel = NULL;
static GtkWidget *g_combo_gain = NULL;

static GtkWidget *g_chk_show_raw = NULL;
static GtkWidget *g_chk_show_filt = NULL;
static GtkWidget *g_chk_show_env = NULL;
static GtkWidget *g_chk_show_mark = NULL;

static GtkWidget *g_ent_blind = NULL;
static GtkWidget *g_chk_tgc = NULL;
static GtkWidget *g_combo_tgc_slope = NULL;
static GtkWidget *g_combo_env_type = NULL;
static GtkWidget *g_combo_method = NULL;
static GtkWidget *g_combo_thresh = NULL;
static GtkWidget *g_chk_zero_snap = NULL;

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
    cmd.decimation     = 1;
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

static void *network_thread_proc(void *arg) {
    (void)arg;
    static uint8_t rx_buf[32768];

    while (g_state.running) {
        ssize_t n = recvfrom(g_state.sock_fd, rx_buf, sizeof(rx_buf), 0, NULL, NULL);
        if (n < 4) {
            continue;
        }

        pthread_mutex_lock(&g_state.mutex);
        g_state.rx_total_packets++;
        pthread_mutex_unlock(&g_state.mutex);

        uint16_t header = (uint16_t)rx_buf[0] | ((uint16_t)rx_buf[1] << 8);

        if (header == MAGIC_RAW || n >= 1000) {
            bool hdr_ok = (header == MAGIC_RAW);

            if ((size_t)n >= sizeof(raw_stream_packet_t)) {
                const raw_stream_packet_t *raw = (const raw_stream_packet_t *)rx_buf;
                uint16_t calc_crc = calc_crc16(rx_buf, sizeof(raw_stream_packet_t) - sizeof(uint16_t));
                bool crc_ok = (calc_crc == raw->crc16);

                uint8_t em = (raw->emitter < 2) ? raw->emitter : 0;
                uint8_t ch = (raw->channel < 4) ? raw->channel : 0;

                pthread_mutex_lock(&g_state.mutex);
                memcpy(g_state.raw_signals[em][ch], raw->samples, sizeof(raw->samples));
                g_state.rx_raw_packets++;
                if (!crc_ok) g_state.err_crc_packets++;
                if (!hdr_ok) g_state.err_hdr_packets++;
                g_state.last_crc_ok = crc_ok;
                g_state.last_hdr_ok = hdr_ok;
                g_state.raw_updated = true;
                pthread_mutex_unlock(&g_state.mutex);
            } else if (n >= 16) {
                const raw_chunk_packet_t *chk = (const raw_chunk_packet_t *)rx_buf;
                uint8_t em = (chk->emitter < 2) ? chk->emitter : 0;
                uint8_t ch = (chk->channel < 4) ? chk->channel : 0;
                uint16_t offset = chk->sample_offset;
                uint16_t count  = chk->samples_count;

                if (count > 0 && (offset + count) <= TOTAL_SAMPLES) {
                    pthread_mutex_lock(&g_state.mutex);
                    memcpy(&g_state.raw_signals[em][ch][offset], chk->samples, count * sizeof(int16_t));
                    g_state.rx_raw_packets++;
                    g_state.raw_updated = true;
                    pthread_mutex_unlock(&g_state.mutex);
                }
            }
        } else if (header == MAGIC_CMD && (size_t)n >= sizeof(config_packet_t)) {
            const config_packet_t *cfg = (const config_packet_t *)rx_buf;
            uint16_t calc_crc = calc_crc16(rx_buf, sizeof(config_packet_t) - sizeof(uint16_t));
            bool crc_ok = (calc_crc == cfg->crc16);

            pthread_mutex_lock(&g_state.mutex);
            g_state.cfg = *cfg;
            g_state.rx_cfg_packets++;
            if (!crc_ok) g_state.err_crc_packets++;
            g_state.cfg_updated = true;
            pthread_mutex_unlock(&g_state.mutex);
        } else {
            bool hdr_ok = (header == MAGIC_TELEM);
            const telemetery_packet_t *telem = (const telemetery_packet_t *)rx_buf;

            bool crc_ok = false;
            if ((size_t)n >= sizeof(telemetery_packet_t)) {
                uint16_t calc_crc = calc_crc16(rx_buf, sizeof(telemetery_packet_t) - sizeof(uint16_t));
                crc_ok = (calc_crc == telem->crc16);
            }

            pthread_mutex_lock(&g_state.mutex);
            g_state.pos_x         = telem->pos_x_mm;
            g_state.pos_y         = telem->pos_y_mm;
            g_state.yaw_rad       = telem->yaw_rad;
            g_state.base_err      = telem->base_err_mm;
            g_state.timestamp     = telem->timestamp_ms;
            g_state.is_valid      = (telem->status_flags & 0x01) != 0;
            g_state.last_crc_ok   = crc_ok;
            g_state.last_hdr_ok   = hdr_ok;
            g_state.rx_telem_packets++;
            if (!crc_ok) g_state.err_crc_packets++;
            if (!hdr_ok) g_state.err_hdr_packets++;
            g_state.telem_updated = true;
            pthread_mutex_unlock(&g_state.mutex);
        }
    }
    return NULL;
}

static gboolean on_scope_draw(GtkWidget *widget, cairo_t *cr, gpointer user_data) {
    (void)user_data;
    GtkAllocation alloc;
    gtk_widget_get_allocation(widget, &alloc);

    int w = alloc.width;
    int h = alloc.height;

    cairo_set_source_rgb(cr, 0.05, 0.06, 0.08);
    cairo_paint(cr);

    if (h < 100 || w < 200) {
        return FALSE;
    }

    pthread_mutex_lock(&g_state.mutex);
    int sel_ch = g_state.selected_channel;
    double gain = g_state.vertical_gain;
    bool show_raw = g_state.show_raw;
    bool show_filt = g_state.show_filtered;
    bool show_env = g_state.show_envelope;
    bool show_mark = g_state.show_marker;

    coba_dsp_config_t dsp_cfg = g_state.dsp_cfg;
    if (g_state.cfg.sound_velocity_m_s > 100.0f) {
        dsp_cfg.sound_speed_m_s = g_state.cfg.sound_velocity_m_s;
    }
    if (g_state.cfg.hardware_delay_us >= 0.0f) {
        dsp_cfg.hardware_delay_us = g_state.cfg.hardware_delay_us;
    }

    int em = (sel_ch >= 0 && sel_ch < 8) ? (sel_ch / 4) : 0;
    int ch = (sel_ch >= 0 && sel_ch < 8) ? (sel_ch % 4) : 0;

    static float s_raw_float[TOTAL_SAMPLES];
    for (int i = 0; i < TOTAL_SAMPLES; i++) {
        s_raw_float[i] = (float)g_state.raw_signals[em][ch][i];
    }
    pthread_mutex_unlock(&g_state.mutex);

    static float s_filtered[TOTAL_SAMPLES];
    static float s_envelope[TOTAL_SAMPLES];
    coba_tof_result_t tof_res;

    coba_dsp_process_channel(s_raw_float,
                             s_filtered,
                             s_envelope,
                             TOTAL_SAMPLES,
                             &dsp_cfg,
                             &tof_res);

    double x_left = 65.0;
    double x_right = w - 20.0;
    double plot_w = x_right - x_left;

    double y_top = 35.0;
    double y_bottom = h - 35.0;
    double y_mid = (y_top + y_bottom) * 0.5;
    double plot_h = y_bottom - y_top;

    /* Мёртвая зона бланкирования */
    double blind_px = (dsp_cfg.blind_zone_us / 6000.0) * plot_w;
    if (blind_px > 0.0 && blind_px < plot_w) {
        cairo_set_source_rgba(cr, 0.40, 0.15, 0.15, 0.25);
        cairo_rectangle(cr, x_left, y_top, blind_px, plot_h);
        cairo_fill(cr);

        cairo_set_source_rgba(cr, 0.85, 0.25, 0.25, 0.6);
        cairo_set_line_width(cr, 1.0);
        cairo_move_to(cr, x_left + blind_px, y_top);
        cairo_line_to(cr, x_left + blind_px, y_bottom);
        cairo_stroke(cr);
    }

    /* Временная сетка */
    cairo_set_source_rgba(cr, 0.20, 0.24, 0.30, 0.8);
    cairo_set_line_width(cr, 1.0);

    for (int t_us = 0; t_us <= 6000; t_us += 1000) {
        double px = x_left + ((double)t_us / 6000.0) * plot_w;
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

    cairo_set_source_rgba(cr, 0.40, 0.45, 0.55, 0.9);
    cairo_move_to(cr, x_left, y_mid);
    cairo_line_to(cr, x_right, y_mid);
    cairo_stroke(cr);

    cairo_set_source_rgba(cr, 0.50, 0.55, 0.65, 0.9);
    cairo_set_line_width(cr, 1.5);
    cairo_rectangle(cr, x_left, y_top, plot_w, plot_h);
    cairo_stroke(cr);

    double y_scale = (plot_h * 0.45) / 2048.0 * gain;

    /* 1. Сырой АЦП */
    if (show_raw) {
        cairo_set_source_rgba(cr, 0.45, 0.50, 0.60, 0.7);
        cairo_set_line_width(cr, 1.0);
        cairo_move_to(cr, x_left, y_mid - s_raw_float[0] * y_scale);
        for (int i = 1; i < TOTAL_SAMPLES; i++) {
            double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
            double py = y_mid - s_raw_float[i] * y_scale;
            cairo_line_to(cr, px, py);
        }
        cairo_stroke(cr);
    }

    /* 2. Полосовой фильтр 40 кГц */
    if (show_filt) {
        cairo_set_source_rgba(cr, 0.15, 0.85, 0.95, 0.9);
        cairo_set_line_width(cr, 1.2);
        cairo_move_to(cr, x_left, y_mid - s_filtered[0] * y_scale);
        for (int i = 1; i < TOTAL_SAMPLES; i++) {
            double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
            double py = y_mid - s_filtered[i] * y_scale;
            cairo_line_to(cr, px, py);
        }
        cairo_stroke(cr);
    }

    /* 3. Огибающая демодулятора */
    if (show_env) {
        cairo_set_source_rgba(cr, 1.00, 0.85, 0.15, 0.95);
        cairo_set_line_width(cr, 1.8);
        cairo_move_to(cr, x_left, y_mid - s_envelope[0] * y_scale);
        for (int i = 1; i < TOTAL_SAMPLES; i++) {
            double px = x_left + ((double)i / TOTAL_SAMPLES) * plot_w;
            double py = y_mid - s_envelope[i] * y_scale;
            cairo_line_to(cr, px, py);
        }
        cairo_stroke(cr);
    }

    /* 4. Отрезок МНК-аппроксимации (если выбран этот метод) */
    if (dsp_cfg.method == COBA_DSP_METHOD_SLOPE_EXTRAPOLATION && tof_res.slope_k > 0.05f) {
        double x_start = tof_res.sub_sample_index;
        double x_end   = tof_res.fit_x_end + 10.0f;
        double y_start_val = tof_res.noise_floor;
        double y_end_val   = tof_res.slope_k * x_end + tof_res.intercept_b;

        double px1 = x_left + (x_start / TOTAL_SAMPLES) * plot_w;
        double py1 = y_mid - y_start_val * y_scale;
        double px2 = x_left + (x_end / TOTAL_SAMPLES) * plot_w;
        double py2 = y_mid - y_end_val * y_scale;

        cairo_set_source_rgba(cr, 1.0, 0.55, 0.1, 0.95);
        cairo_set_line_width(cr, 2.2);
        cairo_move_to(cr, px1, py1);
        cairo_line_to(cr, px2, py2);
        cairo_stroke(cr);
    }

    /* 5. Порог и маркер ToF */
    if (show_mark && tof_res.peak_amplitude > 10.0f) {
        double y_noise = y_mid - tof_res.noise_floor * y_scale;
        cairo_set_source_rgba(cr, 0.2, 0.8, 0.3, 0.7);
        cairo_set_line_width(cr, 1.0);
        double dashes[] = {4.0, 4.0};
        cairo_set_dash(cr, dashes, 2, 0);
        cairo_move_to(cr, x_left, y_noise);
        cairo_line_to(cr, x_right, y_noise);
        cairo_stroke(cr);

        double y_thresh = y_mid - tof_res.threshold_level * y_scale;
        cairo_set_source_rgba(cr, 0.95, 0.25, 0.85, 0.85);
        cairo_set_line_width(cr, 1.2);
        cairo_move_to(cr, x_left, y_thresh);
        cairo_line_to(cr, x_right, y_thresh);
        cairo_stroke(cr);
        cairo_set_dash(cr, NULL, 0, 0);

        if (tof_res.is_valid) {
            double px_front = x_left + (tof_res.sub_sample_index / TOTAL_SAMPLES) * plot_w;
            cairo_set_source_rgba(cr, 1.0, 0.2, 0.2, 0.95);
            cairo_set_line_width(cr, 1.8);
            cairo_move_to(cr, px_front, y_top);
            cairo_line_to(cr, px_front, y_bottom);
            cairo_stroke(cr);

            /* Точка пересечения порога на огибающей */
            double py_dot = y_mid - tof_res.threshold_level * y_scale;
            cairo_arc(cr, px_front, py_dot, 4.5, 0, 2.0 * M_PI);
            cairo_fill(cr);
        }
    }

    const char *names[8] = {
        "T1 -> R0 (PA0)", "T1 -> R1 (PC0)", "T1 -> R2 (PC2)", "T1 -> R3 (PC3)",
        "T2 -> R0 (PA0)", "T2 -> R1 (PC0)", "T2 -> R2 (PC2)", "T2 -> R3 (PC3)"
    };
    const char *cur_name = (sel_ch >= 0 && sel_ch < 8) ? names[sel_ch] : "R0 (PA0)";

    cairo_set_source_rgb(cr, 0.3, 0.9, 0.4);
    cairo_select_font_face(cr, "Monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
    cairo_set_font_size(cr, 13.0);
    cairo_move_to(cr, x_left + 12.0, y_top + 20.0);
    cairo_show_text(cr, cur_name);

    /* HUD параметров ToF */
    double badge_w = 300.0;
    double badge_h = 100.0;
    double badge_x = x_right - badge_w - 10.0;
    double badge_y = y_top + 10.0;

    cairo_set_source_rgba(cr, 0.08, 0.10, 0.14, 0.88);
    cairo_rectangle(cr, badge_x, badge_y, badge_w, badge_h);
    cairo_fill(cr);

    cairo_set_source_rgba(cr, 0.3, 0.4, 0.5, 0.8);
    cairo_set_line_width(cr, 1.0);
    cairo_rectangle(cr, badge_x, badge_y, badge_w, badge_h);
    cairo_stroke(cr);

    cairo_set_font_size(cr, 11.0);
    char buf[128];
    if (tof_res.is_valid) {
        cairo_set_source_rgb(cr, 0.2, 0.9, 0.3);
        snprintf(buf, sizeof(buf), "ToF (акуст): %.1f мкс (D=%.1f мм)", tof_res.tof_microseconds, tof_res.distance_mm);
        cairo_move_to(cr, badge_x + 8.0, badge_y + 18.0);
        cairo_show_text(cr, buf);

        const char *m_str = (dsp_cfg.method == COBA_DSP_METHOD_THRESHOLD) ? "Порог" :
                            (dsp_cfg.method == COBA_DSP_METHOD_SLOPE_EXTRAPOLATION) ? "МНК-наклон" :
                            (dsp_cfg.method == COBA_DSP_METHOD_DUAL_TRACK_BACK) ? "DualTrack" :
                            (dsp_cfg.method == COBA_DSP_METHOD_MAX_SLOPE) ? "MaxSlope" : "Centroid";
        const char *e_str = (dsp_cfg.envelope_type == COBA_ENVELOPE_RECTIFIED_SMOOTH) ? "Выпрямл+ФНЧ" : "I/Q";
        snprintf(buf, sizeof(buf), "Метод: %s (%s) | N=%.2f", m_str, e_str, tof_res.sub_sample_index);
        cairo_move_to(cr, badge_x + 8.0, badge_y + 36.0);
        cairo_show_text(cr, buf);
    } else {
        cairo_set_source_rgb(cr, 1.0, 0.5, 0.2);
        cairo_move_to(cr, badge_x + 8.0, badge_y + 24.0);
        cairo_show_text(cr, "ToF: Поиск импульса (нет эха)");
    }

    cairo_set_source_rgb(cr, 0.8, 0.85, 0.9);
    snprintf(buf, sizeof(buf), "Пик: %.0f LSB | Порог: %.0f LSB (%.0f%%)",
             tof_res.peak_amplitude, tof_res.threshold_level, dsp_cfg.threshold_ratio * 100.0f);
    cairo_move_to(cr, badge_x + 8.0, badge_y + 56.0);
    cairo_show_text(cr, buf);

    snprintf(buf, sizeof(buf), "Шум: %.1f LSB | SNR: %.1f дБ | ВРЧ: %s",
             tof_res.noise_floor, tof_res.snr_db, dsp_cfg.tgc_enable ? "ВКЛ" : "ВЫКЛ");
    cairo_move_to(cr, badge_x + 8.0, badge_y + 76.0);
    cairo_show_text(cr, buf);

    return FALSE;
}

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

    cairo_set_source_rgb(cr, 0.85, 0.85, 0.90);
    cairo_set_line_width(cr, 2.5);
    cairo_rectangle(cr, ox, oy - frame_h_mm * scale, frame_w_mm * scale, frame_h_mm * scale);
    cairo_stroke(cr);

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

    pthread_mutex_lock(&g_state.mutex);
    float px = g_state.pos_x;
    float py = g_state.pos_y;
    float yaw = g_state.yaw_rad;
    bool valid = g_state.is_valid;
    pthread_mutex_unlock(&g_state.mutex);

    double probe_x = ox + px * scale;
    double probe_y = oy - py * scale;

    if (valid) {
        cairo_set_source_rgb(cr, 0.2, 0.9, 0.3);
    } else {
        cairo_set_source_rgb(cr, 1.0, 0.5, 0.1);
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
    bool crc_ok = g_state.last_crc_ok;
    bool hdr_ok = g_state.last_hdr_ok;
    g_state.telem_updated = false;

    bool raw_up = g_state.raw_updated;
    g_state.raw_updated = false;

    uint32_t total_pkts = g_state.rx_total_packets;
    uint32_t telem_pkts = g_state.rx_telem_packets;
    uint32_t raw_pkts   = g_state.rx_raw_packets;
    uint32_t crc_errs   = g_state.err_crc_packets;
    uint32_t hdr_errs   = g_state.err_hdr_packets;

    bool cfg_up = g_state.cfg_updated;
    config_packet_t cfg = g_state.cfg;
    g_state.cfg_updated = false;
    pthread_mutex_unlock(&g_state.mutex);

    char net_buf[256];
    snprintf(net_buf, sizeof(net_buf),
             "UDP RX: %u | Телем: %u | Оцифр: %u | CRC err: %u | Загол err: %u | CRC: %s | Загол: %s",
             total_pkts, telem_pkts, raw_pkts, crc_errs, hdr_errs,
             crc_ok ? "OK" : "ОШИБКА",
             hdr_ok ? "OK" : "НЕСТАНДАРТ");
    gtk_label_set_text(GTK_LABEL(g_lbl_net_stats), net_buf);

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

        if (valid) {
            gtk_label_set_markup(GTK_LABEL(g_lbl_acoustic_status),
                "<span foreground='#2ecc71' weight='bold'>ПЭП: Позиция валидна (База OK)</span>");
        } else {
            gtk_label_set_markup(GTK_LABEL(g_lbl_acoustic_status),
                "<span foreground='#f39c12' weight='bold'>ПЭП: Поиск сигнала / База</span>");
        }

        snprintf(buf, sizeof(buf), "Связь: OK | T_MCU: %u мс", ts);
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

static void on_dsp_params_changed(void) {
    pthread_mutex_lock(&g_state.mutex);
    g_state.show_raw      = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_show_raw));
    g_state.show_filtered = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_show_filt));
    g_state.show_envelope = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_show_env));
    g_state.show_marker   = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_show_mark));

    g_state.dsp_cfg.tgc_enable = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_tgc));
    g_state.dsp_cfg.zero_cross_snap = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g_chk_zero_snap));

    float b_val = (float)atof(gtk_entry_get_text(GTK_ENTRY(g_ent_blind)));
    if (b_val >= 0.0f && b_val <= 3000.0f) {
        g_state.dsp_cfg.blind_zone_us = b_val;
    }

    int tgc_idx = gtk_combo_box_get_active(GTK_COMBO_BOX(g_combo_tgc_slope));
    float slopes[] = {1.0f, 2.0f, 3.0f, 4.5f, 6.0f};
    if (tgc_idx >= 0 && tgc_idx < 5) {
        g_state.dsp_cfg.tgc_slope_db_ms = slopes[tgc_idx];
    }

    int env_idx = gtk_combo_box_get_active(GTK_COMBO_BOX(g_combo_env_type));
    if (env_idx >= 0 && env_idx < 2) {
        g_state.dsp_cfg.envelope_type = (coba_envelope_type_t)env_idx;
    }

    int m_idx = gtk_combo_box_get_active(GTK_COMBO_BOX(g_combo_method));
    if (m_idx >= 0 && m_idx < 5) {
        g_state.dsp_cfg.method = (coba_dsp_method_t)m_idx;
    }

    int t_idx = gtk_combo_box_get_active(GTK_COMBO_BOX(g_combo_thresh));
    float ratios[] = {0.15f, 0.25f, 0.35f, 0.50f, 0.60f, 0.70f};
    if (t_idx >= 0 && t_idx < 6) {
        g_state.dsp_cfg.threshold_ratio = ratios[t_idx];
    }
    pthread_mutex_unlock(&g_state.mutex);

    gtk_widget_queue_draw(g_da_scope);
}

static void on_dsp_widget_changed(GtkWidget *widget, gpointer user_data) {
    (void)widget;
    (void)user_data;
    on_dsp_params_changed();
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
    g_state.selected_channel = 0;
    g_state.vertical_gain    = 1.0;
    g_state.show_raw         = true;
    g_state.show_filtered    = true;
    g_state.show_envelope    = true;
    g_state.show_marker      = true;
    g_state.last_crc_ok      = true;
    g_state.last_hdr_ok      = true;

    coba_dsp_config_default(&g_state.dsp_cfg);

    g_state.sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_state.sock_fd < 0) {
        perror("socket");
        return 1;
    }

    int reuse = 1;
    setsockopt(g_state.sock_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    int rcvbuf = 1024 * 1024;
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

    pthread_t net_thread;
    pthread_create(&net_thread, NULL, network_thread_proc, NULL);

    GtkWidget *window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(window), "C0BA - Акустическое позиционирование ПЭП 2.5 МГц (GTK+ 3)");
    gtk_window_set_default_size(GTK_WINDOW(window), 1540, 920);
    g_signal_connect(window, "destroy", G_CALLBACK(gtk_main_quit), NULL);

    GtkWidget *vbox_main = gtk_box_new(GTK_ORIENTATION_VERTICAL, 4);
    gtk_container_add(GTK_CONTAINER(window), vbox_main);

    /* 1. Верхняя панель сети */
    GtkWidget *top_bar = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_container_set_border_width(GTK_CONTAINER(top_bar), 6);
    gtk_box_pack_start(GTK_BOX(vbox_main), top_bar, FALSE, FALSE, 0);

    gtk_box_pack_start(GTK_BOX(top_bar), gtk_label_new("IP MCU:"), FALSE, FALSE, 0);
    g_entry_ip = gtk_entry_new();
    gtk_entry_set_text(GTK_ENTRY(g_entry_ip), DEFAULT_MCU_IP);
    gtk_box_pack_start(GTK_BOX(top_bar), g_entry_ip, FALSE, FALSE, 0);

    GtkWidget *btn_ip = gtk_button_new_with_label("Применить IP");
    g_signal_connect(btn_ip, "clicked", G_CALLBACK(on_btn_apply_ip), NULL);
    gtk_box_pack_start(GTK_BOX(top_bar), btn_ip, FALSE, FALSE, 0);

    g_chk_stream = gtk_check_button_new_with_label("Поток сырых данных АЦП");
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

    g_lbl_status = gtk_label_new("Связь: Ожидание пакетов...");
    gtk_box_pack_end(GTK_BOX(top_bar), g_lbl_status, FALSE, FALSE, 10);

    /* 2. Панель фильтров, ВРЧ и методов ToF */
    GtkWidget *bar_dsp = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_container_set_border_width(GTK_CONTAINER(bar_dsp), 4);
    gtk_box_pack_start(GTK_BOX(vbox_main), bar_dsp, FALSE, FALSE, 0);

    g_chk_show_raw = gtk_check_button_new_with_label("Сырой АЦП");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_show_raw), TRUE);
    g_signal_connect(g_chk_show_raw, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_show_raw, FALSE, FALSE, 0);

    g_chk_show_filt = gtk_check_button_new_with_label("Фильтр 40 кГц");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_show_filt), TRUE);
    g_signal_connect(g_chk_show_filt, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_show_filt, FALSE, FALSE, 0);

    g_chk_show_env = gtk_check_button_new_with_label("Огибающая");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_show_env), TRUE);
    g_signal_connect(g_chk_show_env, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_show_env, FALSE, FALSE, 0);

    g_chk_show_mark = gtk_check_button_new_with_label("Маркер ToF");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_show_mark), TRUE);
    g_signal_connect(g_chk_show_mark, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_show_mark, FALSE, FALSE, 0);

    /* Мертвая зона бланкирования */
    gtk_box_pack_start(GTK_BOX(bar_dsp), gtk_label_new("Мёртвая зона:"), FALSE, FALSE, 4);
    g_ent_blind = gtk_entry_new();
    gtk_entry_set_text(GTK_ENTRY(g_ent_blind), "350");
    gtk_widget_set_size_request(g_ent_blind, 55, -1);
    g_signal_connect(g_ent_blind, "changed", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_ent_blind, FALSE, FALSE, 0);

    /* ВРЧ (TGC) */
    g_chk_tgc = gtk_check_button_new_with_label("ВРЧ");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_tgc), TRUE);
    g_signal_connect(g_chk_tgc, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_tgc, FALSE, FALSE, 4);

    g_combo_tgc_slope = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_tgc_slope), "1.0 дБ/мс");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_tgc_slope), "2.0 дБ/мс");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_tgc_slope), "3.0 дБ/мс");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_tgc_slope), "4.5 дБ/мс");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_tgc_slope), "6.0 дБ/мс");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_tgc_slope), 2);
    g_signal_connect(g_combo_tgc_slope, "changed", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_combo_tgc_slope, FALSE, FALSE, 0);

    /* Выбор метода огибающей */
    gtk_box_pack_start(GTK_BOX(bar_dsp), gtk_label_new("Огибающая:"), FALSE, FALSE, 4);
    g_combo_env_type = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_env_type), "Выпрямл. + ФНЧ");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_env_type), "Квадратурная (I/Q)");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_env_type), 0);
    g_signal_connect(g_combo_env_type, "changed", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_combo_env_type, FALSE, FALSE, 0);

    /* Метод поиска ToF */
    gtk_box_pack_start(GTK_BOX(bar_dsp), gtk_label_new("Метод:"), FALSE, FALSE, 4);
    g_combo_method = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_method), "Адапт. порог");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_method), "МНК-экстраполяция");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_method), "Двухпорог. (Back-track)");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_method), "Макс. крутизна");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_method), "Центр энергии");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_method), 0); /* THRESHOLD default */
    g_signal_connect(g_combo_method, "changed", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_combo_method, FALSE, FALSE, 0);

    gtk_box_pack_start(GTK_BOX(bar_dsp), gtk_label_new("Порог:"), FALSE, FALSE, 4);
    g_combo_thresh = gtk_combo_box_text_new();
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "15%");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "25%");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "35%");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "50%");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "60%");
    gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(g_combo_thresh), "70%");
    gtk_combo_box_set_active(GTK_COMBO_BOX(g_combo_thresh), 3); /* 50% default */
    g_signal_connect(g_combo_thresh, "changed", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_combo_thresh, FALSE, FALSE, 0);

    /* Чекбокс привязки к переходу нуля */
    g_chk_zero_snap = gtk_check_button_new_with_label("Привязка к нулю");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g_chk_zero_snap), FALSE);
    g_signal_connect(g_chk_zero_snap, "toggled", G_CALLBACK(on_dsp_widget_changed), NULL);
    gtk_box_pack_start(GTK_BOX(bar_dsp), g_chk_zero_snap, FALSE, FALSE, 4);

    /* 3. Сетевая статистика */
    GtkWidget *bar_stats = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_container_set_border_width(GTK_CONTAINER(bar_stats), 2);
    gtk_box_pack_start(GTK_BOX(vbox_main), bar_stats, FALSE, FALSE, 0);

    g_lbl_net_stats = gtk_label_new("UDP RX: 0 | Телем: 0 | Оцифр: 0 | CRC err: 0 | Загол err: 0");
    gtk_box_pack_start(GTK_BOX(bar_stats), g_lbl_net_stats, FALSE, FALSE, 8);

    /* 4. Основная панель */
    GtkWidget *paned = gtk_paned_new(GTK_ORIENTATION_HORIZONTAL);
    gtk_box_pack_start(GTK_BOX(vbox_main), paned, TRUE, TRUE, 0);

    GtkWidget *frame_scope = gtk_frame_new("Осциллограф и анализ ToF фронта (40 кГц, 5000 отсчетов / 6.0 мс)");
    gtk_paned_pack1(GTK_PANED(paned), frame_scope, TRUE, FALSE);

    g_da_scope = gtk_drawing_area_new();
    gtk_widget_set_size_request(g_da_scope, 820, 580);
    g_signal_connect(g_da_scope, "draw", G_CALLBACK(on_scope_draw), NULL);
    gtk_container_add(GTK_CONTAINER(frame_scope), g_da_scope);

    GtkWidget *vbox_right = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
    gtk_paned_pack2(GTK_PANED(paned), vbox_right, FALSE, FALSE);

    GtkWidget *frame_map = gtk_frame_new("2D Положение датчика на рамке рельса (X, Y)");
    gtk_box_pack_start(GTK_BOX(vbox_right), frame_map, TRUE, TRUE, 0);

    g_da_map = gtk_drawing_area_new();
    gtk_widget_set_size_request(g_da_map, 440, 320);
    g_signal_connect(g_da_map, "draw", G_CALLBACK(on_map_draw), NULL);
    gtk_container_add(GTK_CONTAINER(frame_map), g_da_map);

    /* Телеметрия */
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
    g_lbl_acoustic_status = gtk_label_new("ПЭП: Ожидание первого цикла");

    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_x, 0, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_y, 1, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_yaw, 0, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_base_err, 1, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid_telem), g_lbl_acoustic_status, 0, 2, 2, 1);

    /* Калибровочные параметры */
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

    g_timeout_add(25, on_gui_timer, NULL);

    gtk_widget_show_all(window);
    gtk_main();

    g_state.running = false;
    close(g_state.sock_fd);
    pthread_join(net_thread, NULL);
    pthread_mutex_destroy(&g_state.mutex);

    return 0;
}