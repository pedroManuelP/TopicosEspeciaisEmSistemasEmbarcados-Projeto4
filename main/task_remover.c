#include "sistema.h"
#include "esp_log.h"
#include "esp_err.h"

void task_remover(void *pvParameters)
{
    (void)pvParameters;
    comando_cartao_t c;
    while (1) {
        if (xQueueReceive(fila_remocao, &c, portMAX_DELAY) != pdTRUE) continue;
        resposta_cartao_t r = {.resultado = CARTAO_ERRO};
        char chave[9];
        uid_para_chave(c.uid, chave);
        xSemaphoreTake(mutex_nvs, portMAX_DELAY);
        if (c.tipo == REMOCAO_BOTAO && c.revisao != revisao_cartoes()) {
            r.resultado = CARTAO_REPETIR;
        } else {
            uint8_t autorizado = 0;
            esp_err_t erro = nvs_get_u8(banco, chave, &autorizado);
            if (erro == ESP_ERR_NVS_NOT_FOUND || (erro == ESP_OK && autorizado != 1)) {
                r.resultado = CARTAO_AUSENTE;
            } else if (erro == ESP_OK) {
                erro = nvs_erase_key(banco, chave);
                if (erro == ESP_OK) {
                    // Revoga a liberacao assim que a chave e removida, antes do commit.
                    cartoes_modificados(c.uid);
                    erro = nvs_commit(banco);
                }
                if (erro == ESP_OK) {
                    ESP_LOGI("RFID", "Cartao %s removido!", chave);
                    r.resultado = CARTAO_OK;
                } else ESP_LOGE("RFID", "Erro ao remover: %s", esp_err_to_name(erro));
            } else ESP_LOGE("RFID", "Erro ao consultar: %s", esp_err_to_name(erro));
        }
        xSemaphoreGive(mutex_nvs);
        responder_cartao(&c, &r);
    }
}
