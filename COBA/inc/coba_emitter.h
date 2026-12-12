#ifndef COBA_EMITTER_H
#define COBA_EMITTER_H

#include "at32f435_437.h"
#include "coba_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    COBA_EMITTER_1 = 0, /* T1 на выводе PE11 */
    COBA_EMITTER_2 = 1  /* T2 на выводе PF13 */
} coba_emitter_id_t;

/**
 * @brief Инициализация GPIO и таймера формирования импульсов возбуждения 40 кГц
 */
void coba_emitter_init(void);

/**
 * @brief Запуск пачки импульсов 40 кГц на заданном излучателе
 * @param emitter Идентификатор излучателя (COBA_EMITTER_1 или COBA_EMITTER_2)
 */
void coba_emitter_trigger(coba_emitter_id_t emitter);

/**
 * @brief Проверка статуса завершения излучения
 * @return true если излучение пачки завершено
 */
bool coba_emitter_is_busy(void);

#ifdef __cplusplus
}
#endif

#endif /* COBA_EMITTER_H */