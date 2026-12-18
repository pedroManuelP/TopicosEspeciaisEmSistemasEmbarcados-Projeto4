#include "sistema.h"
#include "esp_log.h"
#include "esp_err.h"

#include <stdio.h>
#include <string.h>

void task_consultar(void *pvParameters)
{
    (void)pvParameters;
    comando_cartao_t c;
    while (1) {
        if (xQueueReceive(fila_consulta, &c, portMAX_DELAY) != pdTRUE) continue;
        resposta_cartao_t r = {.resultado = CARTAO_ERRO};
        xSemaphoreTake(mutex_nvs, portMAX_DELAY);
        if (c.tipo == CONSULTA_LISTA) {
            // O buffer pertence ao handler HTTP, que aguarda a resposta.
            size_t pos = 0;
            nvs_iterator_t it = NULL;
            nvs_entry_info_t info;
            c.lista[0] = '\0';
            esp_err_t erro = nvs_entry_find("nvs", "cartoes", NVS_TYPE_U8, &it);
            while (erro == ESP_OK) {
                erro = nvs_entry_info(it, &info);
                if (erro != ESP_OK) break;
                uint8_t autorizado;
                if (uid_valido(info.key) && nvs_get_u8(banco, info.key, &autorizado) == ESP_OK && autorizado == 1) {
                    r.quantidade++;
                    char item[20];
                    int n = snprintf(item, sizeof(item), "%s\"%s\"", pos ? "," : "", info.key);
                    if (!r.truncado && n > 0 && (size_t)n < sizeof(item) && pos + (size_t)n < c.capacidade) {
                        memcpy(c.lista + pos, item, (size_t)n + 1);
                        pos += (size_t)n;
                    } else r.truncado = true;
                }
                erro = nvs_entry_next(&it);
            }
            nvs_release_iterator(it);
            if (erro == ESP_ERR_NVS_NOT_FOUND) r.resultado = CARTAO_OK;
        } else {
            char chave[9];
            uint8_t autorizado = 0;
            uid_para_chave(c.uid, chave);
            esp_err_t erro = nvs_get_u8(banco, chave, &autorizado);
            if (erro == ESP_OK)
                r.resultado = autorizado == 1 ? CARTAO_OK : CARTAO_AUSENTE;
            else if (erro == ESP_ERR_NVS_NOT_FOUND)
                r.resultado = CARTAO_AUSENTE;
            r.revisao = revisao_cartoes();
        }
        xSemaphoreGive(mutex_nvs);
        responder_cartao(&c, &r);
    }
}
