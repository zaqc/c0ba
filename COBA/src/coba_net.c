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

static uint16_t s_ip_ident = 0x1000;

/* Сетевые адреса */
static const uint8_t s_local_mac[6]   = COBA_NET_MAC_ADDR;
static uint8_t       s_target_mac[6]  = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; /* Broadcast по умолчанию */
static const uint8_t s_local_ip[4]    = COBA_NET_LOCAL_IP_ADDR;
static uint8_t       s_target_ip[4]   = COBA_NET_TARGET_IP_ADDR;
static uint16_t      s_target_port    = COBA_NET_TARGET_PORT;

static coba_net_udp_rx_callback_t s_udp_rx_callback = NULL;

/**
 * @brief Расчет 16-битной контрольной суммы сетевых заголовков (RFC 1071)
 */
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
    /* Кольцевой список дескрипторов передачи TX */
    for (uint32_t i = 0; i < COBA_NET_TX_DESC_CNT; i++) {
        s_dma_tx_desc_tab[i].status = EMAC_DMATXDESC_TCH;
        s_dma_tx_desc_tab[i].controlsize = 0;
        s_dma_tx_desc_tab[i].buf1addr = (uint32_t)&s_eth_tx_buff[i][0];
        if (i < (COBA_NET_TX_DESC_CNT - 1)) {
            s_dma_tx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_tx_desc_tab[i + 1];
        } else {
            s_dma_tx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_tx_desc_tab[0];
            s_dma_tx_desc_tab[i].status |= EMAC_DMATXDESC_TER;
        }
    }

    /* Кольцевой список дескрипторов приема RX */
    for (uint32_t i = 0; i < COBA_NET_RX_DESC_CNT; i++) {
        s_dma_rx_desc_tab[i].status = EMAC_DMARXDESC_OWN;
        s_dma_rx_desc_tab[i].controlsize = EMAC_DMARXDESC_RCH | (uint32_t)COBA_NET_BUF_SIZE;
        s_dma_rx_desc_tab[i].buf1addr = (uint32_t)&s_eth_rx_buff[i][0];
        if (i < (COBA_NET_RX_DESC_CNT - 1)) {
            s_dma_rx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_rx_desc_tab[i + 1];
        } else {
            s_dma_rx_desc_tab[i].buf2nextdescaddr = (uint32_t)&s_dma_rx_desc_tab[0];
            s_dma_rx_desc_tab[i].controlsize |= EMAC_DMARXDESC_RER;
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

    /* Проверка соответствия целевого IP нашему контроллеру */
    if (memcmp(&frame[38], s_local_ip, 4) != 0) {
        return;
    }

    /* Обучение и обновление параметров хоста */
    memcpy(s_target_mac, &frame[22], 6);
    memcpy(s_target_ip, &frame[28], 4);

    /* Формирование ARP Reply на входящий ARP Request */
    if (opcode == 0x0001) {
        uint8_t reply[42];

        /* Заголовок Ethernet */
        memcpy(&reply[0], &frame[22], 6);
        memcpy(&reply[6], s_local_mac, 6);
        reply[12] = 0x08; reply[13] = 0x06;

        /* Тело ARP */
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

/**
 * @brief Обработка входящего пакета ICMP Echo Request и генерация Echo Reply (Ping)
 */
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

    /* Обрабатываем только Echo Request: Type 8, Code 0 */
    if (icmp_type != 8 || icmp_code != 0) {
        return;
    }

    /* Проверка соответствия целевого IP адресу нашего контроллера */
    if (memcmp(&frame[30], s_local_ip, 4) != 0) {
        return;
    }

    /* Обучение и обновление параметров хоста */
    memcpy(s_target_mac, &frame[6], 6);
    memcpy(s_target_ip, &frame[26], 4);

    uint16_t icmp_len = ip_total_len - ip_hdr_len;
    if ((14 + 20 + icmp_len) > COBA_NET_BUF_SIZE) {
        return;
    }

    static uint8_t s_icmp_reply_buf[COBA_NET_BUF_SIZE];
    uint32_t idx = 0;

    /* 1. Заголовок Ethernet II (14 байт) */
    memcpy(&s_icmp_reply_buf[0], &frame[6], 6);      /* MAC назначения = MAC хоста */
    memcpy(&s_icmp_reply_buf[6], s_local_mac, 6);     /* MAC источника = MAC контроллера */
    s_icmp_reply_buf[12] = 0x08;
    s_icmp_reply_buf[13] = 0x00;                      /* EtherType: IPv4 */
    idx = 14;

    /* 2. Заголовок IPv4 (20 байт) */
    uint16_t reply_ip_total_len = 20 + icmp_len;
    s_icmp_reply_buf[idx++] = 0x45;                   /* Version 4, IHL 5 */
    s_icmp_reply_buf[idx++] = 0x00;                   /* DSCP / ECN */
    s_icmp_reply_buf[idx++] = (uint8_t)(reply_ip_total_len >> 8);
    s_icmp_reply_buf[idx++] = (uint8_t)(reply_ip_total_len & 0xFF);
    s_icmp_reply_buf[idx++] = frame[18];              /* Identification */
    s_icmp_reply_buf[idx++] = frame[19];
    s_icmp_reply_buf[idx++] = 0x00;                   /* Flags / Fragment offset */
    s_icmp_reply_buf[idx++] = 0x00;
    s_icmp_reply_buf[idx++] = 64;                     /* TTL */
    s_icmp_reply_buf[idx++] = 1;                      /* Protocol: ICMP (1) */
    uint32_t ip_chk_pos = idx;
    s_icmp_reply_buf[idx++] = 0x00;                   /* Обнуление контрольной суммы перед расчетом */
    s_icmp_reply_buf[idx++] = 0x00;
    memcpy(&s_icmp_reply_buf[idx], s_local_ip, 4); idx += 4;  /* IP источника */
    memcpy(&s_icmp_reply_buf[idx], &frame[26], 4); idx += 4;  /* IP назначения = IP хоста */

    /* Контрольная сумма заголовка IPv4 */
    uint16_t ip_checksum = coba_net_calc_checksum(&s_icmp_reply_buf[14], 20);
    s_icmp_reply_buf[ip_chk_pos]     = (uint8_t)(ip_checksum >> 8);
    s_icmp_reply_buf[ip_chk_pos + 1] = (uint8_t)(ip_checksum & 0xFF);

    /* 3. Тело ICMP сообщения (Echo Reply) */
    memcpy(&s_icmp_reply_buf[idx], &frame[icmp_offset], icmp_len);

    s_icmp_reply_buf[idx]     = 0; /* Type: 0 (Echo Reply) */
    s_icmp_reply_buf[idx + 1] = 0; /* Code: 0 */
    s_icmp_reply_buf[idx + 2] = 0; /* Checksum High */
    s_icmp_reply_buf[idx + 3] = 0; /* Checksum Low */

    uint16_t icmp_chk = coba_net_calc_checksum(&s_icmp_reply_buf[idx], icmp_len);
    s_icmp_reply_buf[idx + 2] = (uint8_t)(icmp_chk >> 8);
    s_icmp_reply_buf[idx + 3] = (uint8_t)(icmp_chk & 0xFF);

    idx += icmp_len;

    /* Отправка кадра в сеть */
    coba_net_send_raw(s_icmp_reply_buf, (uint16_t)idx);
}

void coba_net_init(void) {
    /* 1. Настройка GPIO RMII, режима SCFG RMII, 25 МГц (PA8), сброс PHY (PE15) и вывод из сна (PG15) */
    coba_eth_bsp_gpio_init();

    /* 2. Тактирование блока EMAC и контроллера DMA */
    crm_periph_clock_enable(CRM_EMAC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_EMACTX_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_EMACRX_PERIPH_CLOCK, TRUE);

    /* 3. Программный сброс контроллера EMAC (emac_reset сам ожидает сброса DMA) */
    emac_reset();

    /* 4. Настройка делителя частоты тактирования SMI (MDC Clock) */
    emac_clock_range_set();

    /* 5. Инициализация и автоопределение адреса чипа PHY */
    coba_eth_bsp_phy_init();

    /* 6. Конфигурация параметров MAC и DMA контроллера */
    emac_control_config_type emac_control_struct;
    emac_dma_config_type emac_dma_struct;

    emac_control_para_init(&emac_control_struct);
    emac_control_struct.fast_ethernet_speed         = EMAC_SPEED_100MBPS;
    emac_control_struct.duplex_mode                 = EMAC_FULL_DUPLEX;
    emac_control_struct.ipv4_checksum_offload       = TRUE;
    emac_control_struct.interframe_gap              = EMAC_INTERFRAME_GAP_96BIT;
    emac_control_struct.carrier_sense_disable       = FALSE;
    emac_control_struct.receive_own_disable         = FALSE;
    emac_control_struct.retry_disable               = FALSE;
    emac_control_struct.deferral_check              = FALSE;
    emac_control_config(&emac_control_struct);

    emac_dma_para_init(&emac_dma_struct);
    emac_dma_struct.rsf_enable                      = TRUE;
    emac_dma_struct.tsf_enable                      = TRUE;
    emac_dma_struct.osf_enable                      = TRUE;
    emac_dma_struct.aab_enable                      = TRUE;
    emac_dma_config(&emac_dma_struct);

    emac_local_address_set((uint8_t *)s_local_mac);

    /* 7. Инициализация кольцевых дескрипторов DMA */
    coba_net_dma_init();

    /* Первоначальная проверка наличия линка */
    s_net_link_up = coba_eth_bsp_phy_is_linked();

    /* Включение EMAC передачи и приема на уровне MAC */
    emac_trasmitter_enable(TRUE);
    emac_receiver_enable(TRUE);

    /* Запуск передачи и приема DMA (ST: бит 13, SR: бит 1) в OPM */
    EMAC_DMA->opm |= (1U << 13) | (1U << 1);
}

void coba_net_set_udp_callback(coba_net_udp_rx_callback_t callback) {
    s_udp_rx_callback = callback;
}

void coba_net_send_raw(const uint8_t *data, uint16_t len) {
    emac_dma_desc_type *dma_desc = &s_dma_tx_desc_tab[s_tx_desc_index];

    /* Ожидание освобождения дескриптора с перезарядкой DMA */
    uint32_t wait_timeout = 50000;
    while ((dma_desc->status & EMAC_DMATXDESC_OWN) && (--wait_timeout > 0)) {
        EMAC_DMA->tpd = 0U;
        if (EMAC_DMA->sts & (1U << 2)) {
            EMAC_DMA->sts = (1U << 2); /* Сброс TU */
        }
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

    /* Восстановление обязательных битов связного кольца TCH и TER */
    uint32_t desc_status = EMAC_DMATXDESC_FS | EMAC_DMATXDESC_LS | EMAC_DMATXDESC_TCH;
    if (s_tx_desc_index == (COBA_NET_TX_DESC_CNT - 1U)) {
        desc_status |= EMAC_DMATXDESC_TER;
    }
    dma_desc->status = desc_status | EMAC_DMATXDESC_OWN;

    EMAC_DMA->tpd = 0U;
    s_tx_desc_index = (s_tx_desc_index + 1U) % COBA_NET_TX_DESC_CNT;
}

bool coba_net_send_udp(const uint8_t *payload, uint16_t payload_len) {
    /* Максимальный размер полезной нагрузки IP в одном кадре MTU (1500 - 20) */
    const uint16_t max_ip_payload = 1480U;
    uint16_t total_udp_len = 8U + payload_len;
    uint16_t cur_ip_id = s_ip_ident++;

    /* ========================================================================
     * ВАРИАНТ 1: Нефрагментированный пакет (телеметрия, настройки)
     * ======================================================================== */
    if (total_udp_len <= max_ip_payload) {
        emac_dma_desc_type *dma_desc = &s_dma_tx_desc_tab[s_tx_desc_index];

        uint32_t wait_timeout = 100000;
        while ((dma_desc->status & EMAC_DMATXDESC_OWN) && (--wait_timeout > 0)) {
            EMAC_DMA->tpd = 0U;
            if (EMAC_DMA->sts & (1U << 2)) {
                EMAC_DMA->sts = (1U << 2);
            }
        }
        if (dma_desc->status & EMAC_DMATXDESC_OWN) {
            return false;
        }

        uint8_t *frame = (uint8_t *)dma_desc->buf1addr;
        uint32_t idx = 0;

        /* Ethernet Header */
        memcpy(&frame[0], s_target_mac, 6);
        memcpy(&frame[6], s_local_mac, 6);
        frame[12] = 0x08; frame[13] = 0x00;
        idx = 14;

        /* IPv4 Header (20 байт) */
        uint16_t total_ip_len = 20U + total_udp_len;
        frame[idx++] = 0x45;
        frame[idx++] = 0x00;
        frame[idx++] = (uint8_t)(total_ip_len >> 8);
        frame[idx++] = (uint8_t)(total_ip_len & 0xFF);
        frame[idx++] = (uint8_t)(cur_ip_id >> 8);
        frame[idx++] = (uint8_t)(cur_ip_id & 0xFF);
        frame[idx++] = 0x00; /* Flags: DF=0, MF=0 */
        frame[idx++] = 0x00; /* Fragment Offset: 0 */
        frame[idx++] = 64;   /* TTL */
        frame[idx++] = 17;   /* Protocol: UDP */
        uint32_t ip_chk_pos = idx;
        frame[idx++] = 0x00; frame[idx++] = 0x00;
        memcpy(&frame[idx], s_local_ip, 4);  idx += 4;
        memcpy(&frame[idx], s_target_ip, 4); idx += 4;

        uint16_t ip_checksum = coba_net_calc_checksum(&frame[14], 20);
        frame[ip_chk_pos]     = (uint8_t)(ip_checksum >> 8);
        frame[ip_chk_pos + 1] = (uint8_t)(ip_checksum & 0xFF);

        /* UDP Header (8 байт) */
        frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT >> 8);
        frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT & 0xFF);
        frame[idx++] = (uint8_t)(s_target_port >> 8);
        frame[idx++] = (uint8_t)(s_target_port & 0xFF);
        frame[idx++] = (uint8_t)(total_udp_len >> 8);
        frame[idx++] = (uint8_t)(total_udp_len & 0xFF);
        frame[idx++] = 0x00; frame[idx++] = 0x00;

        /* Payload */
        memcpy(&frame[idx], payload, payload_len);
        idx += payload_len;

        if (idx < 60) {
            memset(&frame[idx], 0, 60 - idx);
            idx = 60;
        }

        dma_desc->controlsize = (idx & EMAC_DMATXDESC_TBS1);
        uint32_t desc_status = EMAC_DMATXDESC_FS | EMAC_DMATXDESC_LS | EMAC_DMATXDESC_TCH;
        if (s_tx_desc_index == (COBA_NET_TX_DESC_CNT - 1U)) {
            desc_status |= EMAC_DMATXDESC_TER;
        }
        dma_desc->status = desc_status | EMAC_DMATXDESC_OWN;

        EMAC_DMA->tpd = 0U;
        s_tx_desc_index = (s_tx_desc_index + 1U) % COBA_NET_TX_DESC_CNT;
        return true;
    }

    /* ========================================================================
     * ВАРИАНТ 2: Фрагментированная датаграмма IPv4 (RFC 791) для сырых сигналов
     * Делится на MTU-кадры по 1480 байт полезной нагрузки IP
     * ======================================================================== */
    uint16_t data_offset = 0;
    uint16_t cumulative_ip_payload_sent = 0;
    bool is_first_frag = true;

    while (data_offset < payload_len) {
        emac_dma_desc_type *dma_desc = &s_dma_tx_desc_tab[s_tx_desc_index];

        /* Ожидание освобождения дескриптора с перезарядкой DMA */
        uint32_t wait_timeout = 100000;
        while ((dma_desc->status & EMAC_DMATXDESC_OWN) && (--wait_timeout > 0)) {
            EMAC_DMA->tpd = 0U;
            if (EMAC_DMA->sts & (1U << 2)) {
                EMAC_DMA->sts = (1U << 2); /* Сброс флага Transmit Buffer Unavailable */
            }
        }
        if (dma_desc->status & EMAC_DMATXDESC_OWN) {
            return false;
        }

        uint8_t *frame = (uint8_t *)dma_desc->buf1addr;
        uint32_t idx = 0;

        /* Ethernet Header */
        memcpy(&frame[0], s_target_mac, 6);
        memcpy(&frame[6], s_local_mac, 6);
        frame[12] = 0x08; frame[13] = 0x00;
        idx = 14;

        uint16_t chunk_data_len;
        uint16_t frag_ip_payload_len;
        bool more_fragments;

        if (is_first_frag) {
            /* Первый фрагмент содержит 8 байт UDP-заголовка + до 1472 байт данных */
            uint16_t max_first_data = max_ip_payload - 8U; /* 1472 байта */
            chunk_data_len = (payload_len > max_first_data) ? max_first_data : payload_len;
            frag_ip_payload_len = 8U + chunk_data_len;
            more_fragments = (chunk_data_len < payload_len);
        } else {
            /* Последующие фрагменты содержат до 1480 байт данных БЕЗ UDP-заголовка */
            uint16_t remaining = payload_len - data_offset;
            chunk_data_len = (remaining > max_ip_payload) ? max_ip_payload : remaining;
            frag_ip_payload_len = chunk_data_len;
            more_fragments = (data_offset + chunk_data_len < payload_len);
        }

        /* IPv4 Header (20 байт) */
        uint16_t total_ip_len = 20U + frag_ip_payload_len;
        frame[idx++] = 0x45;
        frame[idx++] = 0x00;
        frame[idx++] = (uint8_t)(total_ip_len >> 8);
        frame[idx++] = (uint8_t)(total_ip_len & 0xFF);
        frame[idx++] = (uint8_t)(cur_ip_id >> 8);
        frame[idx++] = (uint8_t)(cur_ip_id & 0xFF);

        /* Flags и Fragment Offset (в единицах по 8 байт) */
        uint16_t offset_units = cumulative_ip_payload_sent / 8U;
        uint16_t flags_offset = offset_units & 0x1FFFU;
        if (more_fragments) {
            flags_offset |= (1U << 13); /* MF = 1 (More Fragments) */
        }
        frame[idx++] = (uint8_t)(flags_offset >> 8);
        frame[idx++] = (uint8_t)(flags_offset & 0xFF);

        frame[idx++] = 64; /* TTL */
        frame[idx++] = 17; /* Protocol: UDP */
        uint32_t ip_chk_pos = idx;
        frame[idx++] = 0x00; frame[idx++] = 0x00;
        memcpy(&frame[idx], s_local_ip, 4);  idx += 4;
        memcpy(&frame[idx], s_target_ip, 4); idx += 4;

        uint16_t ip_checksum = coba_net_calc_checksum(&frame[14], 20);
        frame[ip_chk_pos]     = (uint8_t)(ip_checksum >> 8);
        frame[ip_chk_pos + 1] = (uint8_t)(ip_checksum & 0xFF);

        /* Если это первый фрагмент, добавляем заголовок UDP */
        if (is_first_frag) {
            frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT >> 8);
            frame[idx++] = (uint8_t)(COBA_NET_LOCAL_PORT & 0xFF);
            frame[idx++] = (uint8_t)(s_target_port >> 8);
            frame[idx++] = (uint8_t)(s_target_port & 0xFF);
            frame[idx++] = (uint8_t)(total_udp_len >> 8);
            frame[idx++] = (uint8_t)(total_udp_len & 0xFF);
            frame[idx++] = 0x00; frame[idx++] = 0x00; /* UDP Checksum = 0 */
            is_first_frag = false;
        }

        /* Копирование порции данных */
        memcpy(&frame[idx], &payload[data_offset], chunk_data_len);
        idx += chunk_data_len;

        if (idx < 60) {
            memset(&frame[idx], 0, 60 - idx);
            idx = 60;
        }

        dma_desc->controlsize = (idx & EMAC_DMATXDESC_TBS1);
        uint32_t desc_status = EMAC_DMATXDESC_FS | EMAC_DMATXDESC_LS | EMAC_DMATXDESC_TCH;
        if (s_tx_desc_index == (COBA_NET_TX_DESC_CNT - 1U)) {
            desc_status |= EMAC_DMATXDESC_TER;
        }
        dma_desc->status = desc_status | EMAC_DMATXDESC_OWN;

        EMAC_DMA->tpd = 0U;
        s_tx_desc_index = (s_tx_desc_index + 1U) % COBA_NET_TX_DESC_CNT;

        data_offset += chunk_data_len;
        cumulative_ip_payload_sent += frag_ip_payload_len;
    }

    return true;
}

void coba_net_flush_tx(void) {
    EMAC_DMA->tpd = 0U;
    if (EMAC_DMA->sts & (1U << 2)) {
        EMAC_DMA->sts = (1U << 2);
    }
}

void coba_net_poll(void) {
    /* Неблокирующее периодическое обновление статуса линка */
    if (s_need_link_check) {
        s_need_link_check = false;
        bool new_link = coba_eth_bsp_phy_is_linked();
        if (new_link != s_net_link_up) {
            s_net_link_up = new_link;
            if (s_net_link_up) {
                bool is_fd = true;
                bool is_100 = true;
                if (coba_eth_bsp_phy_get_speed_duplex(&is_fd, &is_100)) {
                    emac_duplex_mode_set(is_fd ? EMAC_FULL_DUPLEX : EMAC_HALF_DUPLEX);
                    emac_fast_speed_set(is_100 ? EMAC_SPEED_100MBPS : EMAC_SPEED_10MBPS);
                }
            }
        }
    }

    while (!(s_dma_rx_desc_tab[s_rx_desc_index].status & EMAC_DMARXDESC_OWN)) {
        emac_dma_desc_type *rx_desc = &s_dma_rx_desc_tab[s_rx_desc_index];
        uint32_t status = rx_desc->status;

        if (!(status & EMAC_DMARXDESC_ES) &&
             (status & EMAC_DMARXDESC_FS) &&
             (status & EMAC_DMARXDESC_LS)) {

            uint16_t frame_len = (uint16_t)((status & EMAC_DMARXDESC_FL) >> 16);
            if (frame_len > 4) {
                frame_len -= 4; // Отсекаем FCS
            }

            const uint8_t *frame = (const uint8_t *)rx_desc->buf1addr;

            if (frame_len >= 14) {
                uint16_t ether_type = ((uint16_t)frame[12] << 8) | frame[13];

                if (ether_type == 0x0806) {
                    /* Обработка ARP */
                    coba_net_handle_arp(frame, frame_len);
                } else if (ether_type == 0x0800 && frame_len >= 34) {
                    /* Обработка IPv4 */
                    uint8_t ip_proto = frame[23];
                    const uint8_t *dest_ip = &frame[30];

                    bool ip_match = (memcmp(dest_ip, s_local_ip, 4) == 0) || (dest_ip[3] == 255);

                    if (ip_match && ip_proto == 1) {
                        /* Обработка ICMP (Ping / Echo Request) */
                        coba_net_handle_icmp(frame, frame_len);
                    } else if (ip_match && ip_proto == 17 && frame_len >= 42) {
                        /* Обработка UDP */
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

        rx_desc->status |= EMAC_DMARXDESC_OWN;
        EMAC_DMA->rpd = 0U;
        s_rx_desc_index = (s_rx_desc_index + 1) % COBA_NET_RX_DESC_CNT;
    }
}

void coba_net_systick_hook(void) {
    static uint32_t counter = 0;
    if (++counter >= 500) {
        counter = 0;
        s_need_link_check = true;
    }
}

bool coba_net_is_linked(void) {
    return s_net_link_up;
}