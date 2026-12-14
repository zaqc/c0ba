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

    /* Включение тактирования аналоговых портов, АЦП и DMA1 */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);

    /* Делитель тактовой частоты АЦП: HCLK (250 МГц) / 10 = 25.0 МГц */
    adc_common_default_para_init(&adc_common_struct);
    adc_common_struct.div = ADC_HCLK_DIV_10;
    adc_common_config(&adc_common_struct);

    /* Конфигурация выводов в аналоговый режим */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;

    /* PA0 (ADC1_IN0) - Приемник R0 */
    gpio_init_struct.gpio_pins = GPIO_PINS_0;
    gpio_init(GPIOA, &gpio_init_struct);

    /* PC0 (ADC1_IN10) - R1, PC2 (ADC2_IN12) - R2, PC3 (ADC2_IN13) - R3 */
    gpio_init_struct.gpio_pins = GPIO_PINS_0 | GPIO_PINS_2 | GPIO_PINS_3;
    gpio_init(GPIOC, &gpio_init_struct);

    /* ------------------------------------------------------------------------
     * Конфигурация ADC1: каналы 0 (PA0) и 10 (PC0), выборка 2.5 цикла (всего 15 тактов)
     * ------------------------------------------------------------------------ */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode           = TRUE;
    adc_base_struct.repeat_mode             = FALSE; /* Включается программно в момент армирования */
    adc_base_struct.data_align              = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 2;
    adc_base_config(ADC1, &adc_base_struct);

    adc_ordinary_channel_set(ADC1, ADC_CHANNEL_0, 1, ADC_SAMPLETIME_2_5);
    adc_ordinary_channel_set(ADC1, ADC_CHANNEL_10, 2, ADC_SAMPLETIME_2_5);
    adc_ordinary_conversion_trigger_set(ADC1, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);

    /* ------------------------------------------------------------------------
     * Конфигурация ADC2: каналы 12 (PC2) и 13 (PC3), выборка 2.5 цикла
     * ------------------------------------------------------------------------ */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode           = TRUE;
    adc_base_struct.repeat_mode             = FALSE;
    adc_base_struct.data_align              = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 2;
    adc_base_config(ADC2, &adc_base_struct);

    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_12, 1, ADC_SAMPLETIME_2_5);
    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_13, 2, ADC_SAMPLETIME_2_5);
    adc_ordinary_conversion_trigger_set(ADC2, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);

    /* Разрешение DMA запросов от АЦП */
    adc_dma_mode_enable(ADC1, TRUE);
    adc_dma_request_repeat_enable(ADC1, TRUE);
    adc_dma_mode_enable(ADC2, TRUE);
    adc_dma_request_repeat_enable(ADC2, TRUE);

    /* Включение и калибровка АЦП */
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

    /* ------------------------------------------------------------------------
     * Конфигурация DMA1: Channel 1 для ADC1, Channel 2 для ADC2
     * ------------------------------------------------------------------------ */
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

    dma_reset(DMA1_CHANNEL2);
    dma_init_struct.peripheral_base_addr  = (uint32_t)&(ADC2->odt);
    dma_init_struct.memory_base_addr      = (uint32_t)s_acq_context.t1_data.adc2_raw;
    dma_init(DMA1_CHANNEL2, &dma_init_struct);

    /* DMAMUX маппинг на контроллере DMA1 */
    dmamux_enable(DMA1, TRUE);
    dmamux_init(DMA1MUX_CHANNEL1, DMAMUX_DMAREQ_ID_ADC1);
    dmamux_init(DMA1MUX_CHANNEL2, DMAMUX_DMAREQ_ID_ADC2);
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

    /* 1. Остановка преобразований и сброс циклического режима для синхронизации секвенсора на Rank 1 */
    ADC1->ctrl2_bit.rpen = FALSE;
    ADC2->ctrl2_bit.rpen = FALSE;
    adc_ordinary_software_trigger_enable(ADC1, FALSE);
    adc_ordinary_software_trigger_enable(ADC2, FALSE);

    /* 2. Отключение каналов DMA перед перезарядкой */
    dma_channel_enable(DMA1_CHANNEL1, FALSE);
    dma_channel_enable(DMA1_CHANNEL2, FALSE);

    /* 3. Очистка всех флагов DMA */
    dma_flag_clear(DMA1_FDT1_FLAG);
    dma_flag_clear(DMA1_HDT1_FLAG);
    dma_flag_clear(DMA1_DTERR1_FLAG);
    dma_flag_clear(DMA1_FDT2_FLAG);
    dma_flag_clear(DMA1_HDT2_FLAG);
    dma_flag_clear(DMA1_DTERR2_FLAG);

    /* 4. Очистка аппаратных флагов АЦП */
    adc_flag_clear(ADC1, ADC_OCCE_FLAG);
    adc_flag_clear(ADC1, ADC_OCCO_FLAG);
    adc_flag_clear(ADC2, ADC_OCCE_FLAG);
    adc_flag_clear(ADC2, ADC_OCCO_FLAG);

    /* 5. Установка адреса целевого буфера и счетчика передачи (строго 10 000 полуслов) */
    DMA1_CHANNEL1->maddr = addr_adc1;
    DMA1_CHANNEL1->dtcnt = COBA_ADC_DMA_BUFFER_SIZE;
    DMA1_CHANNEL2->maddr = addr_adc2;
    DMA1_CHANNEL2->dtcnt = COBA_ADC_DMA_BUFFER_SIZE;

    /* 6. Включение каналов DMA */
    dma_channel_enable(DMA1_CHANNEL1, TRUE);
    dma_channel_enable(DMA1_CHANNEL2, TRUE);

    /* 7. Включение непрерывного циклического режима АЦП на время сбора пачки */
    ADC1->ctrl2_bit.rpen = TRUE;
    ADC2->ctrl2_bit.rpen = TRUE;
}

void coba_receiver_start_conversion(void) {
    /* Синхронный старт преобразования обоих АЦП с Rank 1 (PA0 и PC2) */
    adc_ordinary_software_trigger_enable(ADC1, TRUE);
    adc_ordinary_software_trigger_enable(ADC2, TRUE);
}

bool coba_receiver_is_completed(coba_emitter_id_t emitter_stage) {
    /* Данные полностью готовы ТОЛЬКО при завершении всех 10 000 отсчетов на обоих каналах DMA */
    if (dma_flag_get(DMA1_FDT1_FLAG) && dma_flag_get(DMA1_FDT2_FLAG)) {
        /* 1. Отключаем непрерывный режим АЦП для сброса секвенсора */
        ADC1->ctrl2_bit.rpen = FALSE;
        ADC2->ctrl2_bit.rpen = FALSE;
        adc_ordinary_software_trigger_enable(ADC1, FALSE);
        adc_ordinary_software_trigger_enable(ADC2, FALSE);

        /* 2. Отключаем DMA */
        dma_channel_enable(DMA1_CHANNEL1, FALSE);
        dma_channel_enable(DMA1_CHANNEL2, FALSE);

        /* 3. Очищаем флаги */
        dma_flag_clear(DMA1_FDT1_FLAG);
        dma_flag_clear(DMA1_FDT2_FLAG);

        adc_flag_clear(ADC1, ADC_OCCE_FLAG);
        adc_flag_clear(ADC1, ADC_OCCO_FLAG);
        adc_flag_clear(ADC2, ADC_OCCE_FLAG);
        adc_flag_clear(ADC2, ADC_OCCO_FLAG);

        /* Барьер памяти для гарантии видимости данных ядром Cortex-M4 */
        __DSB();

        if (emitter_stage == COBA_EMITTER_1) {
            s_acq_context.t1_ready = true;
        } else {
            s_acq_context.t2_ready = true;
        }
        return true;
    }
    return false;
}

bool coba_receiver_has_data(coba_emitter_id_t emitter_stage) {
    return (emitter_stage == COBA_EMITTER_1) ? s_acq_context.t1_ready : s_acq_context.t2_ready;
}

void coba_receiver_abort(coba_emitter_id_t emitter_stage) {
    ADC1->ctrl2_bit.rpen = FALSE;
    ADC2->ctrl2_bit.rpen = FALSE;
    adc_ordinary_software_trigger_enable(ADC1, FALSE);
    adc_ordinary_software_trigger_enable(ADC2, FALSE);

    dma_channel_enable(DMA1_CHANNEL1, FALSE);
    dma_channel_enable(DMA1_CHANNEL2, FALSE);

    dma_flag_clear(DMA1_FDT1_FLAG);
    dma_flag_clear(DMA1_FDT2_FLAG);

    if (emitter_stage == COBA_EMITTER_1) {
        s_acq_context.t1_ready = false;
    } else {
        s_acq_context.t2_ready = false;
    }
}

void coba_receiver_extract_channel(coba_emitter_id_t emitter_stage,
                                   uint8_t rx_index,
                                   int16_t *out_samples) {
    coba_raw_burst_data_t *burst = (emitter_stage == COBA_EMITTER_1) ?
                                   &s_acq_context.t1_data :
                                   &s_acq_context.t2_data;
    const uint16_t *src_buf;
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