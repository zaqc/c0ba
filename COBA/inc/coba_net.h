#ifndef COBA_NET_H
#define COBA_NET_H

#include "at32f435_437.h"
#include "coba_eth_bsp.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Сетевые параметры Ethernet (EMAC / UDP / ARP)
 * ============================================================================ */
#define COBA_NET_LOCAL_IP_ADDR      {192, 168, 1, 50}
#define COBA_NET_TARGET_IP_ADDR     {192, 168, 1, 100}
#define COBA_NET_LOCAL_PORT         5000U
#define COBA_NET_TARGET_PORT        5000U

/* Локальный MAC-адрес: 02:00:C0:BA:00:01 */
#define COBA_NET_MAC_ADDR           {0x02, 0x00, 0xC0, 0xBA, 0x00, 0x01}

#define COBA_NET_BUF_SIZE           1536U
#define COBA_NET_TX_DESC_CNT        32U
#define COBA_NET_RX_DESC_CNT        8U

/**
 * @brief Прототип функции обратного вызова при получении UDP датаграммы
 * @param payload Указатель на тело пакета
 * @param len Длина полезной нагрузки в байтах
 * @param src_ip IP-адрес отправителя
 * @param src_port Порт отправителя
 */
typedef void (*coba_net_udp_rx_callback_t)(const uint8_t *payload,
                                           uint16_t len,
                                           const uint8_t src_ip[4],
                                           uint16_t src_port);

/**
 * @brief Инициализация сетевого контроллера EMAC, DMA дескрипторов и PHY
 */
void coba_net_init(void);

/**
 * @brief Регистрация обработчика входящих UDP датаграмм на локальном порту 5000
 */
void coba_net_set_udp_callback(coba_net_udp_rx_callback_t callback);

/**
 * @brief Неблокирующий опрос кольцевого буфера приема RX DMA (обработка ARP и UDP)
 */
void coba_net_poll(void);

/**
 * @brief Отправка сырого Ethernet кадра
 */
void coba_net_send_raw(const uint8_t *data, uint16_t len);

/**
 * @brief Отправка UDP датаграммы любого размера с автоматической цепочечной фрагментацией IPv4 (RFC 791)
 * @param payload Указатель на полезную нагрузку
 * @param payload_len Размер полезной нагрузки (байт)
 * @return true если пакет успешно передан контроллеру DMA
 */
bool coba_net_send_udp(const uint8_t *payload, uint16_t payload_len);

/**
 * @brief Принудительный запуск передачи всех поставленных в очередь дескрипторов DMA
 */
void coba_net_flush_tx(void);

/**
 * @brief Проверка аппаратного статуса линка
 */
bool coba_net_is_linked(void);

/**
 * @brief Периодический хук проверки статуса соединения (вызывается из SysTick)
 */
void coba_net_systick_hook(void);

#ifdef __cplusplus
}
#endif

#endif /* COBA_NET_H */