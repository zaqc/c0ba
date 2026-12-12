#include "coba_receiver.h"
#include <string.h>

static coba_acquisition_context_t s_acq_context;
static coba_emitter_id_t s_current_stage = COBA_EMITTER_1;

void coba_receiver_init(void) {
    gpio_init_type gpio_init_struct;
    adc_base_config_type adc_base_struct;
    adc_common_config_type adc_common_struct;
    dma_init_type dma_init_struct;

    memset(&s_acq_context, 0, sizeof(s_acq_context));

    /* Включение тактирования портов и периферии */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA2_PERIPH_CLOCK, TRUE);

    /* Делитель тактовой частоты АЦП (HCLK / 6) через общую конфигурацию ADC в v2.1.0 */
    adc_common_default_para_init(&adc_common_struct);
    adc_common_struct.div = ADC_HCLK_DIV_6;
    adc_common_config(&adc_common_struct);

    /* Конфигурация аналоговых входов */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;

    /* PA0 (ADC1_IN0) */
    gpio_init_struct.gpio_pins = GPIO_PINS_0;
    gpio_init(GPIOA, &gpio_init_struct);

    /* PC0 (ADC1_IN10), PC2 (ADC2_IN12), PC3 (ADC2_IN13) */
    gpio_init_struct.gpio_pins = GPIO_PINS_0 | GPIO_PINS_2 | GPIO_PINS_3;
    gpio_init(GPIOC, &gpio_init_struct);

    /* Конфигурация параметров преобразования ADC1 */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode           = TRUE;
    adc_base_struct.repeat_mode             = TRUE;
    adc_base_struct.data_align              = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 2;
    adc_base_config(ADC1, &adc_base_struct);

    adc_ordinary_channel_set(ADC1, ADC_CHANNEL_0, 1, ADC_SAMPLETIME_6_5);
    adc_ordinary_channel_set(ADC1, ADC_CHANNEL_10, 2, ADC_SAMPLETIME_6_5);
    adc_ordinary_conversion_trigger_set(ADC1, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);
    adc_dma_mode_enable(ADC1, TRUE);

    /* Конфигурация параметров преобразования ADC2 */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode           = TRUE;
    adc_base_struct.repeat_mode             = TRUE;
    adc_base_struct.data_align              = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 2;
    adc_base_config(ADC2, &adc_base_struct);

    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_12, 1, ADC_SAMPLETIME_6_5);
    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_13, 2, ADC_SAMPLETIME_6_5);
    adc_ordinary_conversion_trigger_set(ADC2, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);
    adc_dma_mode_enable(ADC2, TRUE);

    /* Калибровка АЦП */
    adc_enable(ADC1, TRUE);
    adc_calibration_init(ADC1);
    while (adc_calibration_init_status_get(ADC1));
    adc_calibration_start(ADC1);
    while (adc_calibration_status_get(ADC1));

    adc_enable(ADC2, TRUE);
    adc_calibration_init(ADC2);
    while (adc_calibration_init_status_get(ADC2));
    adc_calibration_start(ADC2);
    while (adc_calibration_status_get(ADC2));

    /* Настройка DMA1 Channel 1 для ADC1 */
    dma_reset(DMA1_CHANNEL1);
    dma_default_para_init(&dma_init_struct);
    dma_init_struct.buffer_size           = COBA_ADC_DMA_BUFFER_SIZE;
    dma_init_struct.direction             = DMA_DIR_PERIPHERAL_TO_MEMORY;
    dma_init_struct.memory_base_addr      = (uint32_t)s_acq_context.t1_data.adc1_raw;
    dma_init_struct.memory_data_width     = DMA_MEMORY_DATA_WIDTH_HALFWORD;
    dma_init_struct.memory_inc_enable     = TRUE;
    dma_init_struct.peripheral_base_addr  = (uint32_t)&(ADC1->odt);
    dma_init_struct.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_HALFWORD;
    dma_init_struct.peripheral_inc_enable = FALSE;
    dma_init_struct.priority              = DMA_PRIORITY_HIGH;
    dma_init_struct.loop_mode_enable      = FALSE;
    dma_init(DMA1_CHANNEL1, &dma_init_struct);

    /* Настройка DMA2 Channel 1 для ADC2 */
    dma_reset(DMA2_CHANNEL1);
    dma_init_struct.peripheral_base_addr  = (uint32_t)&(ADC2->odt);
    dma_init_struct.memory_base_addr      = (uint32_t)s_acq_context.t1_data.adc2_raw;
    dma_init(DMA2_CHANNEL1, &dma_init_struct);

    /* DMAMUX маппинг в v2.1.0 */
    dmamux_enable(DMA1, TRUE);
    dmamux_enable(DMA2, TRUE);
    dmamux_init(DMA1MUX_CHANNEL1, DMAMUX_DMAREQ_ID_ADC1);
    dmamux_init(DMA2MUX_CHANNEL1, DMAMUX_DMAREQ_ID_ADC2);
}

void coba_receiver_arm(coba_emitter_id_t emitter_stage) {
    s_current_stage = emitter_stage;
    uint32_t addr_adc1 = (emitter_stage == COBA_EMITTER_1) ?
                         (uint32_t)s_acq_context.t1_data.adc1_raw :
                         (uint32_t)s_acq_context.t2_data.adc1_raw;
    uint32_t addr_adc2 = (emitter_stage == COBA_EMITTER_1) ?
                         (uint32_t)s_acq_context.t1_data.adc2_raw :
                         (uint32_t)s_acq_context.t2_data.adc2_raw;

    if (emitter_stage == COBA_EMITTER_1) {
        s_acq_context.t1_ready = false;
    } else {
        s_acq_context.t2_ready = false;
    }

    dma_channel_enable(DMA1_CHANNEL1, FALSE);
    dma_channel_enable(DMA2_CHANNEL1, FALSE);

    DMA1_CHANNEL1->maddr = addr_adc1;
    DMA1_CHANNEL1->dtcnt = COBA_ADC_DMA_BUFFER_SIZE;
    DMA2_CHANNEL1->maddr = addr_adc2;
    DMA2_CHANNEL1->dtcnt = COBA_ADC_DMA_BUFFER_SIZE;

    dma_flag_clear(DMA1_FDT1_FLAG);
    dma_flag_clear(DMA2_FDT1_FLAG);

    dma_channel_enable(DMA1_CHANNEL1, TRUE);
    dma_channel_enable(DMA2_CHANNEL1, TRUE);
}

void coba_receiver_start_conversion(void) {
    adc_ordinary_software_trigger_enable(ADC1, TRUE);
    adc_ordinary_software_trigger_enable(ADC2, TRUE);
}

bool coba_receiver_is_completed(coba_emitter_id_t emitter_stage) {
    if (dma_flag_get(DMA1_FDT1_FLAG) && dma_flag_get(DMA2_FDT1_FLAG)) {
        if (emitter_stage == COBA_EMITTER_1) {
            s_acq_context.t1_ready = true;
        } else {
            s_acq_context.t2_ready = true;
        }
        return true;
    }
    return false;
}

void coba_receiver_extract_channel(coba_emitter_id_t emitter_stage,
                                   uint8_t rx_index,
                                   int16_t *out_samples) {
    coba_raw_burst_data_t *burst = (emitter_stage == COBA_EMITTER_1) ?
                                   &s_acq_context.t1_data :
                                   &s_acq_context.t2_data;
    uint16_t *src_buf;
    uint32_t offset;

    switch (rx_index) {
        case 0: /* R0 -> ADC1, Channel 0 (индексы 0, 2, 4...) */
            src_buf = burst->adc1_raw;
            offset = 0;
            break;
        case 1: /* R1 -> ADC1, Channel 10 (индексы 1, 3, 5...) */
            src_buf = burst->adc1_raw;
            offset = 1;
            break;
        case 2: /* R2 -> ADC2, Channel 12 (индексы 0, 2, 4...) */
            src_buf = burst->adc2_raw;
            offset = 0;
            break;
        case 3: /* R3 -> ADC2, Channel 13 (индексы 1, 3, 5...) */
        default:
            src_buf = burst->adc2_raw;
            offset = 1;
            break;
    }

    for (uint32_t i = 0; i < COBA_SAMPLES_PER_CHANNEL; i++) {
        /* Центрирование относительно среднего уровня АЦП (12 бит: 2048) */
        out_samples[i] = (int16_t)((int32_t)src_buf[2U * i + offset] - 2048);
    }
}