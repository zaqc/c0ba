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
#define COBA_PHY_TARGET_AT_START_DM9162   0  /* AT-START-F437 (DM9162: PG11/13/14, PD8/9/10, PA1/2, PC1) */
#define COBA_PHY_TARGET_CUSTOM_LAN8720    1  /* Custom Board  (LAN8720: PB11/12/13, PD8/9/10, PA1/2, PC1) */

#ifndef COBA_PHY_TARGET_BOARD
#define COBA_PHY_TARGET_BOARD             COBA_PHY_TARGET_AT_START_DM9162
#endif

/* ============================================================================
 * Стандартные регистры IEEE 802.3 PHY
 * ============================================================================ */
#define PHY_REG_BMCR                      0x00U  /* Basic Mode Control Register */
#define PHY_REG_BMSR                      0x01U  /* Basic Mode Status Register */
#define PHY_REG_ID1                       0x02U  /* PHY Identifier 1 */
#define PHY_REG_ID2                       0x03U  /* PHY Identifier 2 */

#define PHY_BMCR_RESET                    0x8000U /* Программный сброс PHY */
#define PHY_BMCR_SPEED_100M               0x2000U /* Скорость 100 Мбит/с */
#define PHY_BMCR_AUTO_NEG_EN              0x1000U /* Разрешение автосогласования */
#define PHY_BMCR_RESTART_AUTO_NEG         0x0200U /* Перезапуск автосогласования */
#define PHY_BMCR_FULL_DUPLEX              0x0100U /* Полный дуплекс */
#define PHY_BMSR_LINK_STATUS              0x0004U /* Флаг наличия линка (Link Up) */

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