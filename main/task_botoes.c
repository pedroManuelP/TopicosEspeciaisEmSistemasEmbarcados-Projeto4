#include "sistema.h"
#include "driver/gpio.h"
#include "esp_log.h"

bool debounce_atualizar(int pino, debounce_t *b)
{
    bool atual = gpio_get_level(pino);
    TickType_t agora = xTaskGetTickCount();

    if (atual != b->anterior) {
        b->anterior = atual;
        b->mudou = agora;
    }

    if (atual != b->estavel && agora - b->mudou >= pdMS_TO_TICKS(30)) {
        b->estavel = atual;

        return true;
    }

    return false;
}

static bool botao_pressionado(int pino, debounce_t *b)
{
    return debounce_atualizar(pino, b) && !b->estavel;
}


void task_botoes(void *pvParameters)
{
    (void)pvParameters;
    debounce_t botao = {.anterior = true, .estavel = true};
    bool nivel_saida = gpio_get_level(PIN_BOTAO_SAIDA);
    debounce_t saida = {.anterior = nivel_saida, .estavel = nivel_saida};
    TickType_t ciclo = xTaskGetTickCount();
    while (1) {
        if (botao_pressionado(PIN_BOTAO_SAIDA, &saida)) {
            evento_botao_t e = BOTAO_SAIDA;
            if (xQueueSend(fila_botoes, &e, 0) != pdTRUE)
                ESP_LOGW("BOTOES", "Fila cheia: pressione novamente");
        }
        if (botao_pressionado(PIN_BOTAO, &botao)) {
            evento_botao_t e = BOTAO_CADASTRO;
            if (xQueueSend(fila_botoes, &e, 0) != pdTRUE)
                ESP_LOGW("BOTOES", "Fila cheia: pressione novamente");
        }
        vTaskDelayUntil(&ciclo, PERIODO_10MS);
    }
}
