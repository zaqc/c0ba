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

    /* 1. Тактирование всех необходимых портов GPIO и конфигуратора SCFG */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOD_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOG_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

    /* 2. Конфигурация режима RMII в SCFG до включения тактирования EMAC */
    scfg_emac_interface_set(SCFG_EMAC_SELECT_RMII);

    /* 3. Генерация 25.000 МГц на PA8 (CLKOUT1) для тактирования XI чипа DM9162:
     *    Кварцевый резонатор HEXT на плате = 8.000 МГц.
     *    Системный PLL настроен на 250.000 МГц (8 МГц / 1 * 125 / 4).
     *    Выбираем источником CLKOUT1 выход PLL и делим на 10 (div1 = 5, div2 = 2):
     *    250 МГц / (5 * 2) = 25.000 МГц
     */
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

    /* Задержка для стабилизации тактовой частоты и запуска встроенного PLL в DM9162 */
    coba_eth_bsp_delay_ms(250);

    /* 4. Настройка сигнальных выводов RMII */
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

    /* Задержка после включения генератора 25 МГц для выхода DM9162 из POR */
    coba_eth_bsp_delay_ms(250);

    s_detected_phy_addr = (COBA_PHY_TARGET_BOARD == COBA_PHY_TARGET_AT_START_DM9162) ? 0x01U : 0x00U;

    /* Автоопределение адреса PHY при необходимости */
    uint16_t id1 = 0;
    if (emac_phy_register_read(s_detected_phy_addr, PHY_REG_ID1, &id1) == ERROR || id1 == 0x0000 || id1 == 0xFFFF) {
        for (uint8_t addr = 0; addr < 32; addr++) {
            if (emac_phy_register_read(addr, PHY_REG_ID1, &id1) == SUCCESS) {
                if (id1 != 0x0000 && id1 != 0xFFFF) {
                    s_detected_phy_addr = addr;
                    break;
                }
            }
        }
    }

    /* Программный сброс PHY через регистр BMCR (бит 15) */
    emac_phy_register_write(s_detected_phy_addr, PHY_REG_BMCR, PHY_BMCR_RESET);

    /* Ожидание сброса флага RESET аппаратной логикой PHY */
    timeout = 500;
    do {
        coba_eth_bsp_delay_ms(2);
        if (emac_phy_register_read(s_detected_phy_addr, PHY_REG_BMCR, &data) == ERROR) {
            break;
        }
    } while ((data & PHY_BMCR_RESET) && (--timeout > 0));

    /*
     * Обязательная технологическая пауза 250 мс для нормализации аналогового тракта
     * и внутреннего умножителя PLL чипа DM9162 (в точности как в эталонном драйвере at32_emac.c)
     */
    coba_eth_bsp_delay_ms(250);

    /*
     * После сброса регистр BMCR чипа DM9162 автоматически переходит в состояние 0x3100
     * (Auto-Negotiation Enabled, 100 Mbps, Full Duplex).
     */

    return true;
}

bool coba_eth_bsp_phy_is_linked(void) {
    uint16_t bmsr = 0;
    /* Двойное чтение BMSR для очистки Latch-Low флага Link Status */
    emac_phy_register_read(s_detected_phy_addr, PHY_REG_BMSR, &bmsr);
    emac_phy_register_read(s_detected_phy_addr, PHY_REG_BMSR, &bmsr);

    return (bmsr & PHY_BMSR_LINK_STATUS) ? true : false;
}

uint8_t coba_eth_bsp_get_phy_address(void) {
    return s_detected_phy_addr;
}