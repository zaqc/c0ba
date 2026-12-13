#ifndef COBA_ETH_BSP_H
#define COBA_ETH_BSP_H

#include "at32f435_437.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Выбор целевой конфигурации PHY
 * ============================================================================ */
#define COBA_PHY_TARGET_AT_START_DM9162   0  /* AT-START-F437 (DM9162: PG11/13/14, PD8/9/10, PA1/2, PC1, PE15, PG15) */
#define COBA_PHY_TARGET_CUSTOM_LAN8720    1  /* Custom Board  (LAN8720: PB11/12/13, PD8/9/10, PA1/2, PC1) */

#ifndef COBA_PHY_TARGET_BOARD
#define COBA_PHY_TARGET_BOARD             COBA_PHY_TARGET_AT_START_DM9162
#endif

/* Физический адрес чипа PHY на шине MDIO (на плате AT-START-F437 равен 0x03) */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
#define COBA_PHY_ADDRESS                  0x03U
#else
#define COBA_PHY_ADDRESS                  0x00U
#endif

/* ============================================================================
 * Регистры IEEE 802.3 и специализированные регистры DM9162 (из at32_emac.h)
 * ============================================================================ */
#define PHY_CONTROL_REG                   0x00U  /* Basic Mode Control Register (BMCR) */
#define PHY_STATUS_REG                    0x01U  /* Basic Mode Status Register (BMSR) */
#define PHY_ID1_REG                       0x02U  /* PHY Identifier 1 */
#define PHY_ID2_REG                       0x03U  /* PHY Identifier 2 */
#define PHY_SPECIFIED_CS_REG              0x11U  /* DM9162 Specified Configuration and Status Register (DSCR) */

#define PHY_RESET                         ((uint16_t)0x8000)
#define PHY_AUTONEGOTIATION               ((uint16_t)0x1000)
#define PHY_RESTART_AUTONEGOTIATION       ((uint16_t)0x0200)

#define PHY_LINKED_STATUS                 ((uint16_t)0x0004) /* Бит 2: физический линк установлен */
#define PHY_AUTONEGO_COMPLETE             ((uint16_t)0x0020) /* Бит 5: автосогласование завершено */

#define PHY_FULL_DUPLEX_100MBPS_BIT       ((uint16_t)0x8000) /* Бит 15 регистра 0x11: Full Duplex 100M */
#define PHY_HALF_DUPLEX_100MBPS_BIT       ((uint16_t)0x4000) /* Бит 14 регистра 0x11: Half Duplex 100M */
#define PHY_FULL_DUPLEX_10MBPS_BIT        ((uint16_t)0x2000) /* Бит 13 регистра 0x11: Full Duplex 10M */
#define PHY_HALF_DUPLEX_10MBPS_BIT        ((uint16_t)0x1000) /* Бит 12 регистра 0x11: Half Duplex 10M */

/**
 * @brief Инициализация тактирования и GPIO интерфейса RMII для выбранного PHY
 */
void coba_eth_bsp_gpio_init(void);

/**
 * @brief Программный сброс и базовая инициализация микросхемы PHY
 * @return true если PHY обнаружен и ответил по SMI (MDIO)
 */
bool coba_eth_bsp_phy_init(void);

/**
 * @brief Проверка аппаратного статуса Link Up
 * @return true если кабель подключен и линк установлен
 */
bool coba_eth_bsp_phy_is_linked(void);

/**
 * @brief Считывание согласованной скорости и дуплекса из регистра 0x11
 * @param is_full_duplex Указатель для записи флага дуплекса (true = Full, false = Half)
 * @param is_100m Указатель для записи скорости (true = 100M, false = 10M)
 * @return true если регистр успешно считан
 */
bool coba_eth_bsp_phy_get_speed_duplex(bool *is_full_duplex, bool *is_100m);

/**
 * @brief Получение текущего физического адреса PHY на шине MDIO
 */
uint8_t coba_eth_bsp_get_phy_address(void);

/**
 * @brief Безопасная аппаратная миллисекундная задержка (DWT CYCCNT, без SysTick)
 */
void coba_eth_bsp_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* COBA_ETH_BSP_H */