#include "coba_eth_bsp.h"

static uint8_t s_detected_phy_addr = 0x01U;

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

    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOD_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

    /* Выбор режима интерфейса RMII для встроенного EMAC в SCFG */
    scfg_emac_interface_set(SCFG_EMAC_SELECT_RMII);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode           = GPIO_MODE_MUX;
    gpio_init_struct.gpio_out_type       = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull           = GPIO_PULL_NONE;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;

    /* ------------------------------------------------------------------------
     * Общие выводы SMI и тактирования:
     * PA1 -> RMII_REF_CLK (MUX 11)
     * PA2 -> RMII_MDIO    (MUX 11)
     * PC1 -> RMII_MDC     (MUX 11)
     * ------------------------------------------------------------------------ */
    gpio_init_struct.gpio_pins = GPIO_PINS_1 | GPIO_PINS_2;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE2, GPIO_MUX_11);

    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOC, &gpio_init_struct);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE1, GPIO_MUX_11);

    /* ------------------------------------------------------------------------
     * Общие выводы приема RMII RX:
     * PD8  -> RMII_CRS_DV (MUX 11)
     * PD9  -> RMII_RXD0   (MUX 11)
     * PD10 -> RMII_RXD1   (MUX 11)
     * ------------------------------------------------------------------------ */
    gpio_init_struct.gpio_pins = GPIO_PINS_8 | GPIO_PINS_8 | GPIO_PINS_10;
    gpio_init_struct.gpio_pins = GPIO_PINS_8 | GPIO_PINS_9 | GPIO_PINS_10;
    gpio_init(GPIOD, &gpio_init_struct);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE8,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE9,  GPIO_MUX_11);
    gpio_pin_mux_config(GPIOD, GPIO_PINS_SOURCE10, GPIO_MUX_11);

    /* ------------------------------------------------------------------------
     * Выводы передачи RMII TX (зависят от целевой платы):
     * ------------------------------------------------------------------------ */
#if (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162)
    /* Плата AT-START-F437: PG11 (TX_EN), PG13 (TXD0), PG14 (TXD1) */
    crm_periph_clock_enable(CRM_GPIOG_PERIPH_CLOCK, TRUE);

    gpio_init_struct.gpio_pins = GPIO_PINS_11 | GPIO_PINS_13 | GPIO_PINS_14;
    gpio_init(GPIOG, &gpio_init_struct);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE11, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE13, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOG, GPIO_PINS_SOURCE14, GPIO_MUX_11);

#elif (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_CUSTOM_LAN8720)
    /* Целевая плата LAN8720: PB11 (TX_EN), PB12 (TXD0), PB13 (TXD1) */
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    gpio_init_struct.gpio_pins = GPIO_PINS_11 | GPIO_PINS_12 | GPIO_PINS_13;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE11, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE12, GPIO_MUX_11);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE13, GPIO_MUX_11);

#else
    #error "Unknown COBA_PHY_TARGET_BOARD specified!"
#endif
}

bool coba_eth_bsp_phy_init(void) {
    /* Автопоиск PHY адреса (0 или 1) */
    bool found = false;
    for (uint8_t addr = 0; addr <= 1; addr++) {
        uint16_t id1 = 0;
        if (emac_phy_register_read(addr, PHY_REG_ID1, &id1) == SUCCESS) {
            if (id1 != 0x0000 && id1 != 0xFFFF) {
                s_detected_phy_addr = addr;
                found = true;
                break;
            }
        }
    }

    if (!found) {
        /* Дефолтный адрес в случае если чип еще удерживается в reset */
        s_detected_phy_addr = (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162) ? 0x01U : 0x00U;
    }

    /* Программный сброс PHY через регистр BMCR */
    emac_phy_register_write(s_detected_phy_addr, PHY_REG_BMCR, PHY_BMCR_RESET);
    coba_eth_bsp_delay_ms(20);

    uint32_t timeout = 50;
    while (timeout--) {
        uint16_t bmcr = 0;
        emac_phy_register_read(s_detected_phy_addr, PHY_REG_BMCR, &bmcr);
        if (!(bmcr & PHY_BMCR_RESET)) {
            break;
        }
        coba_eth_bsp_delay_ms(5);
    }

    /* Запуск автосогласования скорости и дуплекса */
    emac_phy_register_write(s_detected_phy_addr, PHY_REG_BMCR, PHY_BMCR_AUTO_NEG_EN);
    coba_eth_bsp_delay_ms(10);

    return found;
}

bool coba_eth_bsp_phy_is_linked(void) {
    uint16_t bmsr = 0;
    emac_phy_register_read(s_detected_phy_addr, PHY_REG_BMSR, &bmsr);
    return (bmsr & PHY_BMSR_LINK_STATUS) ? true : false;
}

uint8_t coba_eth_bsp_get_phy_address(void) {
    return s_detected_phy_addr;
}