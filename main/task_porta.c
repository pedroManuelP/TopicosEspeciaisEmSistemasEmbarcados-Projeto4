#include "sistema.h"
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"

// A maquina de estados pertence exclusivamente a task da porta.
typedef enum { OCIOSO, AGUARDA_ENTRADA, AGUARDA_SAIDA } estado_passagem_t;
static estado_passagem_t estado = OCIOSO;
static TickType_t inicio_passagem;
static uint8_t uid_passagem[4];

// Estado compartilhado pequeno: nenhuma operacao de NVS/GPIO dentro do spinlock.
static portMUX_TYPE trava_autorizacao = portMUX_INITIALIZER_UNLOCKED;
static uint32_t revisao_nvs;
static bool liberacao_ativa, liberacao_entrada;
static uint8_t uid_ativo[4];
static TickType_t inicio_ativo;

uint32_t revisao_cartoes(void)
{
    portENTER_CRITICAL(&trava_autorizacao);
    uint32_t r = revisao_nvs;
    portEXIT_CRITICAL(&trava_autorizacao);
    return r;
}

void cartoes_modificados(const uint8_t uid_removido[4])
{
    portENTER_CRITICAL(&trava_autorizacao);
    revisao_nvs++;
    if (uid_removido && liberacao_ativa && liberacao_entrada && memcmp(uid_ativo, uid_removido, 4) == 0)
        liberacao_ativa = false;
    portEXIT_CRITICAL(&trava_autorizacao);
    if (uid_removido) acordar_leds();
}

bool porta_amarelo_desejado(void)
{
    TickType_t agora = xTaskGetTickCount();
    portENTER_CRITICAL(&trava_autorizacao);
    bool ativa = liberacao_ativa && agora - inicio_ativo < pdMS_TO_TICKS(TEMPO_PASSAGEM_MS);
    portEXIT_CRITICAL(&trava_autorizacao);
    return ativa;
}

// Abertura e cancelamento disputam a mesma autorizacao de forma atomica.
static bool encerrar_liberacao(void)
{
    TickType_t agora = xTaskGetTickCount();
    portENTER_CRITICAL(&trava_autorizacao);
    bool valida = liberacao_ativa && agora - inicio_ativo < pdMS_TO_TICKS(TEMPO_PASSAGEM_MS);
    liberacao_ativa = false;
    portEXIT_CRITICAL(&trava_autorizacao);
    estado = OCIOSO;
    inicio_passagem = 0;
    acordar_leds();
    return valida;
}

static void verificar_timeout(void)
{
    if (estado != OCIOSO && xTaskGetTickCount() - inicio_passagem >= pdMS_TO_TICKS(TEMPO_PASSAGEM_MS)) {
        encerrar_liberacao();
        ESP_LOGW("PASSAGEM", "Tempo expirado sem passagem confirmada");
        ESP_LOGI("PORTA", "Trava acionada (simulacao)");
    }
}

static void verificar_autorizacao_entrada(void)
{
    if (estado == AGUARDA_ENTRADA && !porta_amarelo_desejado()) {
        encerrar_liberacao();
        ESP_LOGI("PORTA", "Cartao removido; trava acionada (simulacao)");
    }
}

static bool liberar_porta(estado_passagem_t tipo, bool porta_fechada,
                         const uint8_t uid[4], uint32_t revisao)
{
    verificar_timeout();
    if (estado != OCIOSO || !porta_fechada || gpio_get_level(PIN_SENSOR_PORTA) == NIVEL_PORTA_ABERTA) {
        ESP_LOGW("PORTA", "Aguarde o fim da liberacao e feche a porta");
        return false;
    }
    TickType_t agora = xTaskGetTickCount();
    portENTER_CRITICAL(&trava_autorizacao);
    // Nao aceita consulta anterior a uma alteracao na NVS.
    bool ok = tipo == AGUARDA_SAIDA || revisao == revisao_nvs;
    if (ok) {
        liberacao_ativa = true;
        liberacao_entrada = tipo == AGUARDA_ENTRADA;
        if (uid) memcpy(uid_ativo, uid, 4);
        inicio_ativo = agora;
    }
    portEXIT_CRITICAL(&trava_autorizacao);
    if (!ok) return false;
    if (uid) memcpy(uid_passagem, uid, 4);
    inicio_passagem = agora;
    estado = tipo;
    acordar_leds();
    ESP_LOGI("PORTA", "Destrancada por ate 10 segundos (simulacao)");
    return true;
}

// Apenas a transicao fechada -> aberta confirma uma passagem autorizada.
static void evento_porta(void)
{
    verificar_timeout();
    estado_passagem_t tipo = estado;
    if (tipo == OCIOSO) {
        ESP_LOGW("PORTA", "Abertura sem liberacao; nao contabilizada");
        return;
    }
    // Desliga a liberacao antes de registrar a passagem no RTC/LittleFS.
    if (!encerrar_liberacao()) {
        ESP_LOGW("PASSAGEM", "Autorizacao removida ou expirada");
        return;
    }
    ESP_LOGI("PORTA", "Passagem confirmada; trava acionada (simulacao)");
    if (tipo == AGUARDA_ENTRADA) registrar_passagem(uid_passagem, "ENTRADA");
    else registrar_passagem(NULL, "SAIDA");
}

static void falha_solicitacao(void)
{
    ESP_LOGW("PORTA", "Fila de cartoes cheia ou operacao indisponivel");
    piscar_led(PIN_LED_VERMELHO, 10);
}

static void evento_cadastro_fisico(void)
{
    uint8_t uid[4];
    // Copia o ultimo UID e solta o mutex antes de enviar a solicitacao.
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    bool valido = ultimo_uid_valido;
    memcpy(uid, ultimo_uid, 4);
    xSemaphoreGive(mutex_dados);
    if (!valido) piscar_led(PIN_LED_VERMELHO, 2);
    else if (!solicitar_cartao(fila_consulta, CONSULTA_BOTAO, uid, 0)) falha_solicitacao();
}

static void processar_leitura_rfid(const uint8_t uid[4])
{
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    memcpy(ultimo_uid, uid, 4);
    ultimo_uid_valido = true;
    xSemaphoreGive(mutex_dados);
    ESP_LOGI("RFID", "UID: %02X:%02X:%02X:%02X", uid[0], uid[1], uid[2], uid[3]);
    if (!solicitar_cartao(fila_consulta, CONSULTA_RFID, uid, 0)) falha_solicitacao();
}

static void processar_resposta(const resposta_cartao_t *r, bool porta_fechada)
{
    switch (r->tipo) {
        case CONSULTA_RFID:
            if (r->revisao != revisao_cartoes()) {
                if (!solicitar_cartao(fila_consulta, CONSULTA_RFID, r->uid, 0)) falha_solicitacao();
            } else if (r->resultado == CARTAO_OK) {
                ESP_LOGI("RFID", "ACESSO PERMITIDO");
                bool liberada = liberar_porta(AGUARDA_ENTRADA, porta_fechada, r->uid, r->revisao);
                // Se o banco mudou durante a decisao, refaz a consulta.
                if (!liberada && r->revisao != revisao_cartoes()) {
                    if (!solicitar_cartao(fila_consulta, CONSULTA_RFID, r->uid, 0)) falha_solicitacao();
                } else piscar_led(PIN_LED_VERDE, 3);
            } else {
                ESP_LOGW("RFID", "ACESSO NEGADO");
                piscar_led(PIN_LED_VERMELHO, 3);
                registrar_negado(r->uid);
            }
            break;
        case CONSULTA_BOTAO:
            if (r->resultado == CARTAO_OK) {
                if (!solicitar_cartao(fila_remocao, REMOCAO_BOTAO, r->uid, r->revisao)) falha_solicitacao();
            } else if (r->resultado == CARTAO_AUSENTE) {
                if (!solicitar_cartao(fila_cadastro, CADASTRO_BOTAO, r->uid, r->revisao)) falha_solicitacao();
            } else falha_solicitacao();
            break;
        case CADASTRO_BOTAO:
        case REMOCAO_BOTAO:
            if (r->resultado == CARTAO_REPETIR) {
                if (!solicitar_cartao(fila_consulta, CONSULTA_BOTAO, r->uid, 0)) falha_solicitacao();
            } else if (r->resultado == CARTAO_OK) {
                verificar_autorizacao_entrada();
                piscar_led(r->tipo == REMOCAO_BOTAO ? PIN_LED_VERMELHO : PIN_LED_VERDE, 5);
            } else piscar_led(PIN_LED_VERMELHO, 10);
            break;
        default: break;
    }
}

void task_porta(void *pvParameters)
{
    (void)pvParameters;
    bool nivel_porta = gpio_get_level(PIN_SENSOR_PORTA);
    debounce_t porta = {.anterior = nivel_porta, .estavel = nivel_porta};
    TickType_t ciclo = xTaskGetTickCount();
    while (1) {
        verificar_timeout();
        verificar_autorizacao_entrada();
        if (debounce_atualizar(PIN_SENSOR_PORTA, &porta) && porta.estavel == NIVEL_PORTA_ABERTA)
            evento_porta();
        bool porta_fechada = porta.estavel != NIVEL_PORTA_ABERTA;
        evento_botao_t botao;
        if (xQueueReceive(fila_botoes, &botao, 0) == pdTRUE) {
            if (botao == BOTAO_SAIDA) liberar_porta(AGUARDA_SAIDA, porta_fechada, NULL, 0);
            else evento_cadastro_fisico();
        }
        resposta_cartao_t r;
        if (xQueueReceive(fila_respostas_porta, &r, 0) == pdTRUE)
            processar_resposta(&r, porta_fechada);
        leitura_rfid_t leitura;
        if (xQueueReceive(fila_rfid, &leitura, 0) == pdTRUE)
            processar_leitura_rfid(leitura.uid);
        // Evita monopolizar o nucleo se o RTC ou o LittleFS atrasarem o ciclo.
        if (xTaskGetTickCount() - ciclo >= PERIODO_10MS) ciclo = xTaskGetTickCount();
        vTaskDelayUntil(&ciclo, PERIODO_10MS);
    }
}
