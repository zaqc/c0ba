#include "coba_net.h"
#include <string.h>

/* Буферы и дескрипторы EMAC DMA с выравниванием по 4 байта */
static __attribute__((aligned(4))) emac_dma_desc_type s_dma_tx_desc_tab[COBA_NET_TX_DESC_CNT];
static __attribute__((aligned(4))) emac_dma_desc_type s_dma_rx_desc_tab[COBA_NET_RX_DESC_CNT];
static __attribute__((aligned(4))) uint8_t s_eth_tx_buff[COBA_NET_TX_DESC_CNT][COBA_NET_BUF_SIZE];
static __attribute__((aligned(4))) uint8_t s_eth_rx_buff[COBA_NET_RX_DESC_CNT][COBA_NET_BUF_SIZE];

static uint32_t s_tx_desc_index = 0;
static uint32_t s_rx_desc_index = 0;
static volatile bool s_net_link_up = false;
static volatile bool s_need_link_check = false;
static volatile bool s_speed_configured = false;

static uint16_t s_ip_ident = 0x1000;

/* Сетевые адреса */
static const uint8_t s_local_mac[6]   = COBA_NET_MAC_ADDR;
static uint8_t       s_target_mac[6]  = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; /* Broadcast по умолчанию */
static const uint8_t s_local_ip[4]    = COBA_NET_LOCAL_IP_ADDR;
static uint8_t       s_target_ip[4]   = COBA_NET_TARGET_IP_ADDR;
static uint16_t      s_target_port    = COBA_NET_TARGET_PORT;

static coba_net_udp_rx_callback_t s_udp_rx_callback = NULL;

static uint16_t coba_net_calc_checksum(const uint8_t *data, uint32_t length) {
    uint32_t sum = 0;
    while (length > 1) {
        sum += ((uint32_t)(*data) << 8) | *(data + 1);
        data += 2;
        length -= 2;
    }
    if (length == 1) {
        sum += ((uint32_t)(*data) << 8);
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    return (uint16_t)(~sum);
}

static void coba_net_dma_init(void) {
    /* Кольцевой список дескрипторов передачи TX (строго связный режим TCH) */
    for (uint32_t i = 0; i < COBA_NET_TX_DESC_CNT; i++) {
        s_dma_tx_desc_tab[i].status = EMAC_DMATXDESC_TCH;
        s_dma_tx_desc_tab[i].controlsize = 0;
        s_dma_tx_desc_tab[i].buf1addr = (uint32_t)&s_eth_tx_buff[i][0];
        if (i < (COBA_NET_TX_DESC_CNT - 1U)) {
            s_dma_tx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_tx_desc_tab[i + 1U];
        } else {
            /* Замыкание кольца передачи на нулевой дескриптор через указатель перехода */
            s_dma_tx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_tx_desc_tab[0];
        }
    }

    /* Кольцевой список дескрипторов приема RX */
    for (uint32_t i = 0; i < COBA_NET_RX_DESC_CNT; i++) {
        s_dma_rx_desc_tab[i].status = EMAC_DMARXDESC_OWN;
        s_dma_rx_desc_tab[i].controlsize = EMAC_DMARXDESC_RCH | (uint32_t)COBA_NET_BUF_SIZE;
        s_dma_rx_desc_tab[i].buf1addr = (uint32_t)&s_eth_rx_buff[i][0];
        if (i < (COBA_NET_RX_DESC_CNT - 1U)) {
            s_dma_rx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_rx_desc_tab[i + 1U];
        } else {
            s_dma_rx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_rx_desc_tab[0];
        }
    }

    EMAC_DMA->tdladdr = (uint32_t)&s_dma_tx_desc_tab[0];
    EMAC_DMA->rdladdr = (uint32_t)&s_dma_rx_desc_tab[0];

    s_tx_desc_index = 0;
    s_rx_desc_index = 0;
}

static void coba_net_handle_arp(const uint8_t *frame, uint16_t len) {
    if (len < 42) {
        return;
    }

    uint16_t hw_type    = ((uint16_t)frame[14] << 8) | frame[15];
    uint16_t proto_type = ((uint16_t)frame[16] << 8) | frame[17];
    uint16_t opcode     = ((uint16_t)frame[20] << 8) | frame[21];

    if (hw_type != 0x0001 || proto_type != 0x0800) {
        return;
    }

    /* Проверка целевого IP адреса */
    if (memcmp(&frame[38], s_local_ip, 4) != 0) {
        return;
    }

    /* Запоминаем MAC и IP запрашивающего хоста */
    memcpy(s_target_mac, &frame[22], 6);
    memcpy(s_target_ip, &frame[28], 4);

    /* Формирование ARP Reply на входящий ARP Request */
    if (opcode == 0x0001) {
        uint8_t reply[42];

        /* Ethernet II */
        memcpy(&reply[0], &frame[22], 6);
        memcpy(&reply[6], s_local_mac, 6);
        reply[12] = 0x08; reply[13] = 0x06;

        /* ARP payload */
        reply[14] = 0x00; reply[15] = 0x01;
        reply[16] = 0x08; reply[17] = 0x00;
        reply[18] = 6;    reply[19] = 4;
        reply[20] = 0x00; reply[21] = 0x02; /* Reply */

        memcpy(&reply[22], s_local_mac, 6);
        memcpy(&reply[28], s_local_ip, 4);
        memcpy(&reply[32], &frame[22], 6);
        memcpy(&reply[38], &frame[28], 4);

        coba_net_send_raw(reply, sizeof(reply));
    }
}

static void coba_net_handle_icmp(const uint8_t *frame, uint16_t frame_len) {
    if (frame_len < 34 + 8) {
        return;
    }

    uint8_t ip_ihl = frame[14] & 0x0F;
    uint16_t ip_hdr_len = (uint16_t)ip_ihl * 4;
    if (ip_hdr_len < 20 || frame_len < (14 + ip_hdr_len + 8)) {
        return;
    }

    uint16_t ip_total_len = ((uint16_t)frame[16] << 8) | frame[17];
    if (ip_total_len < (ip_hdr_len + 8) || frame_len < (14 + ip_total_len)) {
        return;
    }

    uint32_t icmp_offset = 14 + ip_hdr_len;
    uint8_t icmp_type = frame[icmp_offset];
    uint8_t icmp_code = frame[icmp_offset + 1];

    if (icmp_type != 8 || icmp_code != 0) {
        return;
    }

    if (memcmp(&frame[30], s_local_ip, 4) != 0) {
        return;
    }

    memcpy(s_target_mac, &frame[6], 6);
    memcpy(s_target_ip, &frame[26], 4);

    uint16_t icmp_len = ip_total_len - ip_hdr_len;
    if ((14 + 20 + icmp_len) > COBA_NET_BUF_SIZE) {
        return;
    }

    static uint8_t s_icmp_reply_buf[COBA_NET_BUF_SIZE];
    uint32_t idx = 0;

    /* 1. Ethernet II Header */
    memcpy(&s_icmp_reply_buf[0], &frame[6], 6);
    memcpy(&s_icmp_reply_buf[6], s_local_mac, 6);
    s_icmp_reply_buf[12] = 0x08;
    s_icmp_reply_buf[13] = 0x00;
    idx = 14;

    /* 2. IPv4 Header */
    uint16_t reply_ip_total_len = 20 + icmp_len;
    s_icmp_reply_buf[idx++] = 0x45;
    s_icmp_reply_buf[idx++] = 0x00;
    s_icmp_reply_buf[idx++] = (uint8_t)(reply_ip_total_len >> 8);
    s_icmp_reply_buf[idx++] = (uint8_t)(reply_ip_total_len & 0xFF);
    s_icmp_reply_buf[idx++] = frame[18];
    s_icmp_reply_buf[idx++] = frame[19];
    s_icmp_reply_buf[idx++] = 0x00;
    s_icmp_reply_buf[idx++] = 0x00;
    s_icmp_reply_buf[idx++] = 64;
    s_icmp_reply_buf[idx++] = 1; /* ICMP */
    uint32_t ip_chk_pos = idx;
    s_icmp_reply_buf[idx++] = 0x00;
    s_icmp_reply_buf[idx++] = 0x00;
    memcpy(&s_icmp_reply_buf[idx], s_local_ip, 4); idx += 4;
    memcpy(&s_icmp_reply_buf[idx], &frame[26], 4); idx += 4;

    uint16_t ip_checksum = coba_net_calc_checksum(&s_icmp_reply_buf[14], 20);
    s_icmp_reply_buf[ip_chk_pos]     = (uint8_t)(ip_checksum >> 8);
    s_icmp_reply_buf[ip_chk_pos + 1] = (uint8_t)(ip_checksum & 0xFF);

    /* 3. ICMP Echo Reply */
    memcpy(&s_icmp_reply_buf[idx], &frame[icmp_offset], icmp_len);

    s_icmp_reply_buf[idx]     = 0; /* Echo Reply */
    s_icmp_reply_buf[idx + 1] = 0;
    s_icmp_reply_buf[idx + 2] = 0;
    s_icmp_reply_buf[idx + 3] = 0;

    uint16_t icmp_chk = coba_net_calc_checksum(&s_icmp_reply_buf[idx], icmp_len);
    s_icmp_reply_buf[idx + 2] = (uint8_t)(icmp_chk >> 8);
    s_icmp_reply_buf[idx + 3] = (uint8_t)(icmp_chk & 0xFF);

    idx += icmp_len;

    coba_net_send_raw(s_icmp_reply_buf, (uint16_t)idx);
}

void coba_net_init(void) {
    /* 1. Тактирование блока EMAC и линий тактирования RX/TX */
    crm_periph_clock_enable(CRM_EMAC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_EMACTX_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_EMACRX_PERIPH_CLOCK, TRUE);

    /* 2. Инициализация выводов RMII, тактового генератора 25 МГц (PA8) и аппаратного сброса PHY */
    coba_eth_bsp_gpio_init();

    /* 3. Аппаратный сброс контроллера EMAC и шины DMA */
    emac_reset();
    emac_dma_software_reset_set();
    while (emac_dma_software_reset_get() == SET);

    /* 4. Настройка делителя частоты тактирования SMI (MDC Clock <= 2.5 МГц) */
    emac_clock_range_set();

    /* 5. Инициализация регистров микросхемы PHY DM9162 */
    coba_eth_bsp_phy_init();

    /* 6. Конфигурация параметров MAC уровня контроллера EMAC */
    emac_control_config_type emac_control_struct;
    emac_control_para_init(&emac_control_struct);
    emac_control_struct.fast_ethernet_speed         = EMAC_SPEED_100MBPS;
    emac_control_struct.duplex_mode                 = EMAC_FULL_DUPLEX;
    emac_control_struct.ipv4_checksum_offload       = FALSE;
    emac_control_struct.interframe_gap              = EMAC_INTERFRAME_GAP_96BIT;
    emac_control_struct.carrier_sense_disable       = FALSE;
    emac_control_struct.receive_own_disable         = FALSE;
    emac_control_struct.retry_disable               = FALSE;
    emac_control_struct.deferral_check              = FALSE;
    emac_control_config(&emac_control_struct);

    /* Включение Promiscuous Mode (бит 0 PR регистра frmf) для гарантированного приема всех пакетов */
    EMAC->frmf |= 0x00000001U;

    /* 7. Конфигурация параметров контроллера DMA (строго по стандарту AT32 BSP) */
    emac_dma_config_type emac_dma_struct;
    emac_dma_para_init(&emac_dma_struct);
    emac_dma_struct.rsf_enable                      = TRUE;
    emac_dma_struct.tsf_enable                      = TRUE;
    emac_dma_struct.osf_enable                      = TRUE;
    emac_dma_struct.aab_enable                      = TRUE;
    emac_dma_struct.usp_enable                      = TRUE;
    emac_dma_struct.fb_enable                       = TRUE;
    emac_dma_struct.flush_rx_disable                = TRUE;
    emac_dma_struct.rx_dma_pal                      = EMAC_DMA_PBL_32;
    emac_dma_struct.tx_dma_pal                      = EMAC_DMA_PBL_32;
    emac_dma_struct.priority_ratio                  = EMAC_DMA_2_RX_1_TX;
    emac_dma_config(&emac_dma_struct);

    emac_local_address_set((uint8_t *)s_local_mac);

    /* 8. Инициализация кольцевых дескрипторов DMA */
    coba_net_dma_init();

    /* 9. Проверка линка и согласование скорости/дуплекса */
    s_net_link_up = coba_eth_bsp_phy_is_linked();
    s_speed_configured = false;
    if (s_net_link_up) {
        bool is_fd = true, is_100 = true;
        if (coba_eth_bsp_phy_get_speed_duplex(&is_fd, &is_100)) {
            emac_duplex_mode_set(is_fd ? EMAC_FULL_DUPLEX : EMAC_HALF_DUPLEX);
            emac_fast_speed_set(is_100 ? EMAC_SPEED_100MBPS : EMAC_SPEED_10MBPS);
            s_speed_configured = true;
        }
    }

    /* 10. Полноценный запуск EMAC: очистка TX FIFO, включение MAC и DMA */
    emac_start();
}

void coba_net_set_udp_callback(coba_net_udp_rx_callback_t callback) {
    s_udp_rx_callback = callback;
}

void coba_net_send_raw(const uint8_t *data, uint16_t len) {
    if (!s_net_link_up) {
        return;
    }

    emac_dma_desc_type *dma_desc = &s_dma_tx_desc_tab[s_tx_desc_index];

    uint32_t wait_timeout = 50000;
    while ((dma_desc->status & EMAC_DMATXDESC_OWN) && (--wait_timeout > 0)) {
        if (EMAC_DMA->sts & (1U << 2)) EMAC_DMA->sts = (1U << 2);
        if (EMAC_DMA->sts & (1U << 1)) {
            EMAC_DMA->sts = (1U << 1);
            EMAC_DMA->opm |= (1U << 13);
        }
        EMAC_DMA->tpd = 0U;
    }

    if (dma_desc->status & EMAC_DMATXDESC_OWN) {
        return;
    }

    uint8_t *frame = (uint8_t *)dma_desc->buf1addr;
    memcpy(frame, data, len);

    if (len < 60) {
        memset(&frame[len], 0, 60 - len);
        len = 60;
    }

    dma_desc->controlsize = (len & EMAC_DMATXDESC_TBS1);
    dma_desc->status = EMAC_DMATXDESC_FS | EMAC_DMATXDESC_LS | EMAC_DMATXDESC_TCH | EMAC_DMATXDESC_OWN;

    __DSB();
    EMAC_DMA->tpd = 0U;
    s_tx_desc_index = (s_tx_desc_index + 1U) % COBA_NET_TX_DESC_CNT;
}

bool coba_net_send_udp(const uint8_t *payload, uint16_t payload_len) {
    if (!s_net_link_up) {
        return false;
    }

    const uint16_t FRAG_MAX_IP_PAYLOAD = 1440U; /* 180 блоков по 8 байт (кратно 8 для смещения IPv4) */
    uint32_t total_udp_bytes = 8U + payload_len; /* 8 байт заголовок UDP + размер данных */

    /* Расчет необходимого числа дескрипторов DMA */
    uint32_t num_frags = (total_udp_bytes + FRAG_MAX_IP_PAYLOAD - 1U) / FRAG_MAX_IP_PAYLOAD;
    if (num_frags > (COBA_NET_TX_DESC_CNT / 2U)) {
        return false;
    }

    /* 1. Блокирующее ожидание освобождения ВСЕХ num_frags дескрипторов в кольце DMA */
    while (1) {
        bool all_free = true;
        for (uint32_t k = 0; k < num_frags; k++) {
            uint32_t idx = (s_tx_desc_index + k) % COBA_NET_TX_DESC_CNT;
            if (s_dma_tx_desc_tab[idx].status & EMAC_DMATXDESC_OWN) {
                all_free = false;
                break;
            }
        }
        if (all_free) {
            break;
        }

        /* Принудительное пробуждение передачи DMA в случае временной остановки */
        if (EMAC_DMA->sts & ((1U << 1) | (1U << 2) | (1U << 5))) {
            EMAC_DMA->sts = ((1U << 1) | (1U << 2) | (1U << 5));
            EMAC_DMA->opm |= (1U << 13);
        }
        EMAC_DMA->tpd = 0U;

        /* Выход при физической потере линка кабеля для исключения вечного зависания */
        if (!coba_eth_bsp_phy_is_linked()) {
            return false;
        }
    }

    uint16_t cur_ip_id = s_ip_ident++;

    /* 2. Запись фрагментов напрямую в память буферов свободных дескрипторов DMA */
    uint32_t ip_payload_sent = 0;  /* Смещение относительно начала исходной UDP-датаграммы */
    uint32_t user_data_offset = 0; /* Смещение относительно буфера полезной нагрузки payload */

    for (uint32_t frag = 0; frag < num_frags; frag++) {
        uint32_t d_idx = (s_tx_desc_index + frag) % COBA_NET_TX_DESC_CNT;
        uint8_t *frame = (uint8_t *)s_dma_tx_desc_tab[d_idx].buf1addr;

        uint32_t remaining_ip_payload = total_udp_bytes - ip_payload_sent;
        bool is_last = (remaining_ip_payload <= FRAG_MAX_IP_PAYLOAD);
        uint16_t frag_ip_payload_len = is_last ? (uint16_t)remaining_ip_payload : FRAG_MAX_IP_PAYLOAD;

        /* Смещение фрагмента в 8-байтных блоках (RFC 791) */
        uint16_t frag_offset_blocks = (uint16_t)(ip_payload_sent / 8U);

        /* Формирование 16-битного поля Flags / Fragment Offset:
         * Бит 13: MF (More Fragments) = 1 для всех фрагментов, кроме последнего.
         * Биты 12..0: Fragment Offset в 8-байтных блоках. */
        uint16_t flags_offset = (frag_offset_blocks & 0x1FFFU);
        if (!is_last) {
            flags_offset |= 0x2000U; /* Установка бита More Fragments (MF = 1) */
        }

        uint32_t idx = 0;

        /* Заголовок Ethernet II (14 байт) */
        memcpy(&frame[0], s_target_mac, 6);
        memcpy(&frame[6], s_local_mac, 6);
        frame[12] = 0x08;
        frame[13] = 0x00; /* IPv4 EtherType */
        idx = 14;

        /* Заголовок IPv4 (20 байт) */
        uint16_t ip_total_len = 20U + frag_ip_payload_len;
        frame[idx++] = 0x45; /* Version 4, IHL 5 */
        frame[idx++] = 0x00; /* DSCP / ECN */
        frame[idx++] = (uint8_t)(ip_total_len >> 8);
        frame[idx++] = (uint8_t)(ip_total_len & 0xFF);
        frame[idx++] = (uint8_t)(cur_ip_id >> 8);
        frame[idx++] = (uint8_t)(cur_ip_id & 0xFF);
        frame[idx++] = (uint8_t)(flags_offset >> 8);
        frame[idx++] = (uint8_t)(flags_offset & 0xFF);
        frame[idx++] = 64;   /* TTL */
        frame[idx++] = 17;   /* Protocol: UDP */

        uint32_t ip_chk_pos = idx;
        frame[idx++] = 0x00; /* Обнуление контрольной суммы перед вычислением */
        frame[idx++] = 0x00;

        memcpy(&frame[idx], s_local_ip, 4);  idx += 4;
        memcpy(&frame[idx], s_target_ip, 4); idx += 4;

        /* Расчет контрольной суммы заголовка IPv4 (RFC 791) */
        uint16_t ip_chk = coba_net_calc_checksum(&frame[14], 20);
        frame[ip_chk_pos]     = (uint8_t)(ip_chk >> 8);
        frame[ip_chk_pos + 1] = (uint8_t)(ip_chk & 0xFF);

        /* Полезная нагрузка IPv4 фрагмента */
        if (frag == 0) {
            /* Первый фрагмент (Offset = 0) содержит 8-байтный заголовок UDP */
            uint16_t full_udp_len = (uint16_t)total_udp_bytes;
            frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT >> 8);
            frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT & 0xFF);
            frame[idx++] = (uint8_t)(s_target_port >> 8);
            frame[idx++] = (uint8_t)(s_target_port & 0xFF);
            frame[idx++] = (uint8_t)(full_udp_len >> 8);
            frame[idx++] = (uint8_t)(full_udp_len & 0xFF);
            frame[idx++] = 0x00; /* Контрольная сумма UDP отключена */
            frame[idx++] = 0x00;

            uint16_t chunk_data_len = frag_ip_payload_len - 8U;
            memcpy(&frame[idx], &payload[user_data_offset], chunk_data_len);
            idx += chunk_data_len;
            user_data_offset += chunk_data_len;
            ip_payload_sent += frag_ip_payload_len;
        } else {
            /* Последующие фрагменты содержат только порции пользовательских данных */
            memcpy(&frame[idx], &payload[user_data_offset], frag_ip_payload_len);
            idx += frag_ip_payload_len;
            user_data_offset += frag_ip_payload_len;
            ip_payload_sent += frag_ip_payload_len;
        }

        /* Выравнивание до минимальной длины кадра Ethernet (60 байт без FCS) */
        if (idx < 60) {
            memset(&frame[idx], 0, 60 - idx);
            idx = 60;
        }

        s_dma_tx_desc_tab[d_idx].controlsize = (idx & EMAC_DMATXDESC_TBS1);
    }

    /* 3. Атомарная зарядка цепочки дескрипторов в обратном порядке (от последнего к первому).
     * Это гарантирует, что контроллер DMA не начнет выборку, пока не будет активирован дескриптор 0 */
    for (int32_t k = (int32_t)num_frags - 1; k >= 0; k--) {
        uint32_t d_idx = (s_tx_desc_index + (uint32_t)k) % COBA_NET_TX_DESC_CNT;
        s_dma_tx_desc_tab[d_idx].status = EMAC_DMATXDESC_FS | EMAC_DMATXDESC_LS | 
                                          EMAC_DMATXDESC_TCH | EMAC_DMATXDESC_OWN;
    }

    /* 4. Барьер синхронизации данных Cortex-M4 и строб запуска передачи DMA */
    __DSB();
    s_tx_desc_index = (s_tx_desc_index + num_frags) % COBA_NET_TX_DESC_CNT;
    EMAC_DMA->tpd = 0U;

    return true;
}

void coba_net_flush_tx(void) {
    if (EMAC_DMA->sts & ((1U << 1) | (1U << 2) | (1U << 5))) {
        EMAC_DMA->sts = ((1U << 1) | (1U << 2) | (1U << 5));
        EMAC_DMA->opm |= (1U << 13);
    }
    __DSB();
    EMAC_DMA->tpd = 0U;
}

void coba_net_poll(void) {
    /* Автовосстановление передачи при зависании DMA */
    if (EMAC_DMA->sts & ((1U << 1) | (1U << 2) | (1U << 5))) {
        EMAC_DMA->sts = ((1U << 1) | (1U << 2) | (1U << 5));
        EMAC_DMA->opm |= (1U << 13);
        EMAC_DMA->tpd = 0U;
    }

    /* Периодическая проверка линка и динамическое обновление параметров PHY */
    if (s_need_link_check) {
        s_need_link_check = false;
        bool new_link = coba_eth_bsp_phy_is_linked();
        if (new_link != s_net_link_up || (new_link && !s_speed_configured)) {
            s_net_link_up = new_link;
            if (s_net_link_up) {
                bool is_fd = true;
                bool is_100 = true;
                if (coba_eth_bsp_phy_get_speed_duplex(&is_fd, &is_100)) {
                    emac_duplex_mode_set(is_fd ? EMAC_FULL_DUPLEX : EMAC_HALF_DUPLEX);
                    emac_fast_speed_set(is_100 ? EMAC_SPEED_100MBPS : EMAC_SPEED_10MBPS);
                    s_speed_configured = true;
                    coba_eth_bsp_delay_ms(10);
                    emac_start();
                }
            } else {
                s_speed_configured = false;
                emac_stop();
            }
        }
    }

    /* Обработка принятых кадров RX DMA */
    while (!(s_dma_rx_desc_tab[s_rx_desc_index].status & EMAC_DMARXDESC_OWN)) {
        emac_dma_desc_type *rx_desc = &s_dma_rx_desc_tab[s_rx_desc_index];
        uint32_t status = rx_desc->status;

        if (!(status & EMAC_DMARXDESC_ES) &&
             (status & EMAC_DMARXDESC_FS) &&
             (status & EMAC_DMARXDESC_LS)) {

            uint16_t frame_len = (uint16_t)((status & EMAC_DMARXDESC_FL) >> 16);
            if (frame_len > 4) {
                frame_len -= 4; /* Отсекаем FCS */
            }

            const uint8_t *frame = (const uint8_t *)rx_desc->buf1addr;

            if (frame_len >= 14) {
                uint16_t ether_type = ((uint16_t)frame[12] << 8) | frame[13];

                if (ether_type == 0x0806) {
                    coba_net_handle_arp(frame, frame_len);
                } else if (ether_type == 0x0800 && frame_len >= 34) {
                    uint8_t ip_proto = frame[23];
                    const uint8_t *dest_ip = &frame[30];

                    bool ip_match = (memcmp(dest_ip, s_local_ip, 4) == 0) || (dest_ip[3] == 255);

                    if (ip_match && ip_proto == 1) {
                        coba_net_handle_icmp(frame, frame_len);
                    } else if (ip_match && ip_proto == 17 && frame_len >= 42) {
                        uint16_t dest_port = ((uint16_t)frame[36] << 8) | frame[37];
                        uint16_t src_port  = ((uint16_t)frame[34] << 8) | frame[35];

                        if (dest_port == COBA_NET_LOCAL_PORT) {
                            memcpy(s_target_mac, &frame[6], 6);
                            memcpy(s_target_ip, &frame[26], 4);
                            s_target_port = src_port;

                            uint16_t udp_len = ((uint16_t)frame[38] << 8) | frame[39];
                            if (udp_len >= 8 && (udp_len - 8) <= (frame_len - 42)) {
                                if (s_udp_rx_callback != NULL) {
                                    s_udp_rx_callback(&frame[42], udp_len - 8, &frame[26], src_port);
                                }
                            }
                        }
                    }
                }
            }
        }

        /* Возврат дескриптора контроллеру DMA с очисткой статуса кадра */
        rx_desc->status = EMAC_DMARXDESC_OWN;
        __DSB();
        EMAC_DMA->rpd = 0U;
        s_rx_desc_index = (s_rx_desc_index + 1U) % COBA_NET_RX_DESC_CNT;
    }
}

void coba_net_systick_hook(void) {
    static uint32_t counter = 0;
    if (++counter >= 200) {
        counter = 0;
        s_need_link_check = true;
    }
}

bool coba_net_is_linked(void) {
    return s_net_link_up;
}