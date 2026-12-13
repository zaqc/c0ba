#include <stddef.h>
#include "coba_eth_bsp.h"

static uint8_t s_detected_phy_addr = COBA_PHY_ADDRESS;

void coba_eth_bsp_delay_ms(uint32_t ms) {
    uint32_t ticks_per_ms = system_core_clock / 1000U;
    while (ms--) {
        uint32_t start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < ticks_per_ms) {
            __NOP();
        }
    }
}

void coba_eth_bsp_gpio_init(void) {
    gpio_init_type gpio_init_struct;

    /* 1. Включение тактирования портов GPIO и конфигуратора SCFG */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOD_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOG_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

    /* 2. Конфигурация режима RMII в SCFG СТРОГО до включения тактирования контроллера EMAC */
    scfg_emac_interface_set(SCFG_EMAC_SELECT_RMII);

    /* 3. Генерация 25.000 МГц на PA8 (CLKOUT1) для тактирования XI чипа DM9162 */
    crm_clock_out1_set(CRM_CLKOUT1_PLL);
    crm_clkout_div_set(CRM_CLKOUT_INDEX_1, CRM_CLKOUT_DIV1_5, CRM_CLKOUT_DIV2_2);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;

    /* PA8 -> CLKOUT1 (MUX 0, выдача 25 МГц на вывод XI чипа DM9162) */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE8, GPIO_MUX_0);
    gpio_init_struct.gpio_pins = GPIO_PINS_8;
    gpio_init(GPIOA, &gpio_init_struct);

    /* 4. Настройка аппаратного управления питанием и сбросом чипа DM9162 на плате AT-START-F437:
     *    PG15: вход PWRDN чипа DM9162 (LOW = нормальная работа, HIGH = Power Down)
     *    PE15: вход RST# чипа DM9162 (LOW = Reset, HIGH = Normal)
     */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_mode           = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;

    /* Настройка PG15 (PWRDN) */
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOG, &gpio_init_struct);

    /* Настройка PE15 (RST#) */
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOE, &gpio_init_struct);

    /* Вывод PHY из режима Power Down: подача LOW на PG15 */
    gpio_bits_reset(GPIOG, GPIO_PINS_15);

    /* Аппаратный импульс сброса PHY через PE15 */
    gpio_bits_reset(GPIOE, GPIO_PINS_15);
    coba_eth_bsp_delay_ms(10);
    gpio_bits_set(GPIOE, GPIO_PINS_15);
    coba_eth_bsp_delay_ms(50);
#endif

    /* 5. Настройка сигнальных выводов интерфейса RMII */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;

    /* PA2 -> MDIO */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE2, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_2;
    gpio_init(GPIOA, &gpio_init_struct);

    /* PC1 -> MDC */
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE1, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOC, &gpio_init_struct);

    /* PD8 -> CRS_DV, PD9 -> RXD0, PD10 -> RXD1 */
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE8,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE9,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE10, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_8 | GPIO_PINS_9 | GPIO_PINS_10;
    gpio_init(GPIOD, &gpio_init_struct);

    /* PA1 -> RMII_REF_CLK (50 МГц от PHY) */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOA, &gpio_init_struct);

    /* Выводы передачи RMII TX */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    /* PG11 -> TX_EN, PG13 -> TXD0, PG14 -> TXD1 */
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE11, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE13, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE14, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_11 | GPIO_PINS_13 | GPIO_PINS_14;
    gpio_init(GPIOG, &gpio_init_struct);

#elif (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_CUSTOM_LAN8720)
    /* PB11 -> TX_EN, PB12 -> TXD0, PB13 -> TXD1 */
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE11, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE12, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE13, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_11 | GPIO_PINS_12 | GPIO_PINS_13;
    gpio_init(GPIOB, &gpio_init_struct);
#endif
}

bool coba_eth_bsp_phy_init(void) {
    uint16_t data = 0;
    uint32_t timeout = 0;
    bool found = false;

    /* Проверка адреса по умолчанию (0x03 для AT-START DM9162) */
    s_detected_phy_addr = COBA_PHY_ADDRESS;
    uint16_t id1 = 0;
    if (emac_phy_register_read(s_detected_phy_addr, PHY_ID1_REG, &id1) == SUCCESS &&
        id1 != 0x0000 && id1 != 0xFFFF) {
        found = true;
    } else {
        /* Автопоиск адреса PHY на шине MDIO (0..31) */
        for (uint8_t addr = 0; addr < 32; addr++) {
            if (emac_phy_register_read(addr, PHY_ID1_REG, &id1) == SUCCESS) {
                if (id1 != 0x0000 && id1 != 0xFFFF) {
                    s_detected_phy_addr = addr;
                    found = true;
                    break;
                }
            }
        }
    }

    if (!found) {
        s_detected_phy_addr = COBA_PHY_ADDRESS;
    }

    /* Программный сброс PHY через регистр BMCR (бит 15) */
    emac_phy_register_write(s_detected_phy_addr, PHY_CONTROL_REG, PHY_RESET);

    /* Ожидание завершения сброса чипом PHY */
    timeout = 500;
    do {
        coba_eth_bsp_delay_ms(2);
        if (emac_phy_register_read(s_detected_phy_addr, PHY_CONTROL_REG, &data) == ERROR) {
            break;
        }
    } while ((data & PHY_RESET) && (--timeout > 0));

    coba_eth_bsp_delay_ms(100);

    /* Включение автосогласования скорости и дуплекса */
    emac_phy_register_write(s_detected_phy_addr, PHY_CONTROL_REG,
                            PHY_AUTONEGOTIATION | PHY_RESTART_AUTONEGOTIATION);
    coba_eth_bsp_delay_ms(50);

    return true;
}

bool coba_eth_bsp_phy_is_linked(void) {
    uint16_t bmsr = 0;
    /* Двойное чтение BMSR для очистки флага Latch-Low */
    emac_phy_register_read(s_detected_phy_addr, PHY_STATUS_REG, &bmsr);
    emac_phy_register_read(s_detected_phy_addr, PHY_STATUS_REG, &bmsr);

    return (bmsr & PHY_LINKED_STATUS) ? true : false;
}

bool coba_eth_bsp_phy_get_speed_duplex(bool *is_full_duplex, bool *is_100m) {
    uint16_t val = 0;
    if (emac_phy_register_read(s_detected_phy_addr, PHY_SPECIFIED_CS_REG, &val) != SUCCESS) {
        return false;
    }

#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    if (val & PHY_FULL_DUPLEX_100MBPS_BIT) {
        if (is_full_duplex) *is_full_duplex = true;
        if (is_100m) *is_100m = true;
    } else if (val & PHY_HALF_DUPLEX_100MBPS_BIT) {
        if (is_full_duplex) *is_full_duplex = false;
        if (is_100m) *is_100m = true;
    } else if (val & PHY_FULL_DUPLEX_10MBPS_BIT) {
        if (is_full_duplex) *is_full_duplex = true;
        if (is_100m) *is_100m = false;
    } else {
        if (is_full_duplex) *is_full_duplex = false;
        if (is_100m) *is_100m = false;
    }
#else
    if (is_full_duplex) *is_full_duplex = (val & (1U << 4)) ? true : false;
    if (is_100m) *is_100m = (val & (1U << 2)) ? false : true;
#endif

    return true;
}

uint8_t coba_eth_bsp_get_phy_address(void) {
    return s_detected_phy_addr;
}