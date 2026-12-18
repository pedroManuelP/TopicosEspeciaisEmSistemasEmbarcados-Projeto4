#include "sistema.h"
#include "esp_log.h"
#include "esp_err.h"

void task_cadastrar(void *pvParameters)
{
    (void)pvParameters;
    comando_cartao_t c;
    while (1) {
        if (xQueueReceive(fila_cadastro, &c, portMAX_DELAY) != pdTRUE) continue;
        resposta_cartao_t r = {.resultado = CARTAO_ERRO};
        char chave[9];
        uid_para_chave(c.uid, chave);
        xSemaphoreTake(mutex_nvs, portMAX_DELAY);
        if (c.tipo == CADASTRO_BOTAO && c.revisao != revisao_cartoes()) {
            // Uma alteracao concorrente exige refazer a consulta do botao.
            r.resultado = CARTAO_REPETIR;
        } else {
            uint8_t autorizado = 0;
            esp_err_t erro = nvs_get_u8(banco, chave, &autorizado);
            if (erro == ESP_OK && autorizado == 1) {
                ESP_LOGW("RFID", "Cartao %s ja cadastrado", chave);
                r.resultado = CARTAO_OK;
            } else if (erro == ESP_OK || erro == ESP_ERR_NVS_NOT_FOUND) {
                erro = nvs_set_u8(banco, chave, 1);
                if (erro == ESP_OK) {
                    cartoes_modificados(NULL);
                    erro = nvs_commit(banco);
                }
                if (erro == ESP_OK) {
                    ESP_LOGI("RFID", "Cartao %s cadastrado!", chave);
                    r.resultado = CARTAO_OK;
                } else ESP_LOGE("RFID", "Erro ao cadastrar: %s", esp_err_to_name(erro));
            } else ESP_LOGE("RFID", "Erro ao consultar: %s", esp_err_to_name(erro));
        }
        xSemaphoreGive(mutex_nvs);
        responder_cartao(&c, &r);
    }
}
