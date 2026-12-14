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

    /* 1. Тактирование всех задействованных портов GPIO и конфигуратора SCFG */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOD_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOG_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

    /* 2. Конфигурация интерфейса RMII в SCFG до инициализации EMAC */
    scfg_emac_interface_set(SCFG_EMAC_SELECT_RMII);

    /* 3. Генерация 25.000 МГц на выводе PA8 (CLKOUT1 от PLL 250 МГц) для входа XI чипа DM9162 */
    crm_clock_out1_set(CRM_CLKOUT1_PLL);
    crm_clkout_div_set(CRM_CLKOUT_INDEX_1, CRM_CLKOUT_DIV1_5, CRM_CLKOUT_DIV2_2);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;

    /* PA8 -> CLKOUT1 (MUX 0) */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE8, GPIO_MUX_0);
    gpio_init_struct.gpio_pins = GPIO_PINS_8;
    gpio_init(GPIOA, &gpio_init_struct);

    /* 4. Аппаратный сброс и питание чипа DM9162 на отладочной плате AT-START-F437:
     *    PG15: PWRDN (активный LOW — нормальный режим, HIGH — спящий режим)
     *    PE15: RST#  (активный LOW — аппаратный сброс)
     */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_mode           = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;

    /* PG15 (PWRDN) */
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOG, &gpio_init_struct);

    /* PE15 (RST#) */
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOE, &gpio_init_struct);

    /* Вывод DM9162 из режима пониженного энергопотребления (Power Down = 0) */
    gpio_bits_reset(GPIOG, GPIO_PINS_15);

    /* Формирование аппаратного импульса сброса */
    gpio_bits_reset(GPIOE, GPIO_PINS_15);
    coba_eth_bsp_delay_ms(10);
    gpio_bits_set(GPIOE, GPIO_PINS_15);
    coba_eth_bsp_delay_ms(50);
#endif

    /* 5. Настройка сигнальных линий интерфейса RMII */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;

    /* PA2 -> MDIO (MUX 11) */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE2, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_2;
    gpio_init(GPIOA, &gpio_init_struct);

    /* PC1 -> MDC (MUX 11) */
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE1, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOC, &gpio_init_struct);

    /* PD8 -> CRS_DV, PD9 -> RXD0, PD10 -> RXD1 (MUX 11) */
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE8,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE9,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE10, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_8 | GPIO_PINS_9 | GPIO_PINS_10;
    gpio_init(GPIOD, &gpio_init_struct);

    /* PA1 -> RMII_REF_CLK 50 МГц (MUX 11) */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOA, &gpio_init_struct);

    /* Линии передачи RMII TX */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    /* PG11 -> TX_EN, PG13 -> TXD0, PG14 -> TXD1 (MUX 11) */
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE11, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE13, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE14, GPIO_MUX_11);
    gpio_init_struct.gpio_pins = GPIO_PINS_11 | GPIO_PINS_13 | GPIO_PINS_14;
    gpio_init(GPIOG, &gpio_init_struct);
#else
    /* PB11 -> TX_EN, PB12 -> TXD0, PB13 -> TXD1 (MUX 11) */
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

    s_detected_phy_addr = COBA_PHY_ADDRESS;
    uint16_t id1 = 0;

    /* Проверка физического адреса чипа на шине MDIO */
    if (emac_phy_register_read(s_detected_phy_addr, PHY_ID1_REG, &id1) == SUCCESS &&
        id1 != 0x0000 && id1 != 0xFFFF) {
        found = true;
    } else {
        /* Автосканирование адресов PHY (0..31) */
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

    timeout = 500;
    do {
        coba_eth_bsp_delay_ms(2);
        if (emac_phy_register_read(s_detected_phy_addr, PHY_CONTROL_REG, &data) == ERROR) {
            break;
        }
    } while ((data & PHY_RESET) && (--timeout > 0));

    coba_eth_bsp_delay_ms(50);

    /* Запуск автосогласования скорости и дуплекса */
    emac_phy_register_write(s_detected_phy_addr, PHY_CONTROL_REG,
                            PHY_AUTONEGOTIATION | PHY_RESTART_AUTONEGOTIATION);
    coba_eth_bsp_delay_ms(20);

    return true;
}

bool coba_eth_bsp_phy_is_linked(void) {
    uint16_t bmsr = 0;
    /* Читаем дважды для сброса флага Latch-Low */
    emac_phy_register_read(s_detected_phy_addr, PHY_STATUS_REG, &bmsr);
    emac_phy_register_read(s_detected_phy_addr, PHY_STATUS_REG, &bmsr);

    return (bmsr & PHY_LINKED_STATUS) ? true : false;
}

bool coba_eth_bsp_phy_get_speed_duplex(bool *is_full_duplex, bool *is_100m) {
    uint16_t bmsr = 0;
    /* Проверяем завершение автосогласования (бит 5: Auto-Negotiation Complete) */
    emac_phy_register_read(s_detected_phy_addr, PHY_STATUS_REG, &bmsr);
    if (!(bmsr & PHY_AUTONEGO_COMPLETE)) {
        return false;
    }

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