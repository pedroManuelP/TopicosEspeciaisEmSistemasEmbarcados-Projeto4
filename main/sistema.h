#ifndef SISTEMA_H
#define SISTEMA_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "nvs.h"

#define RFID_SCK   18
#define RFID_MISO  19
#define RFID_MOSI  23
#define RFID_SS     5
#define RFID_RST   27
#define PIN_BOTAO         32
#define PIN_LED_VERDE     25
#define PIN_LED_VERMELHO  26
#define PIN_LED_AMARELO   14
#define PIN_BOTAO_SAIDA   13
#define PIN_SENSOR_PORTA 4
#define TEMPO_PASSAGEM_MS 10000
#define NIVEL_PORTA_ABERTA 1
#define PERIODO_10MS ((TickType_t)(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1))

typedef struct { uint8_t uid[4]; } leitura_rfid_t;
typedef enum { BOTAO_CADASTRO, BOTAO_SAIDA } evento_botao_t;
typedef struct { int pino; int vezes; } comando_led_t;
typedef struct { bool anterior; bool estavel; TickType_t mudou; } debounce_t;

// A consulta retorna a revisao da NVS; uma resposta antiga nao libera a porta.
typedef enum { CONSULTA_RFID, CONSULTA_BOTAO, CONSULTA_HTTP, CONSULTA_LISTA,
               CADASTRO_BOTAO, REMOCAO_BOTAO, CADASTRO_HTTP, REMOCAO_HTTP } tipo_cartao_t;
typedef enum { CARTAO_OK, CARTAO_AUSENTE, CARTAO_ERRO, CARTAO_REPETIR } resultado_cartao_t;
typedef struct {
    tipo_cartao_t tipo;
    uint8_t uid[4];
    uint32_t revisao;
    QueueHandle_t retorno;
    char *lista;
    size_t capacidade;
} comando_cartao_t;
typedef struct {
    tipo_cartao_t tipo;
    uint8_t uid[4];
    uint32_t revisao;
    resultado_cartao_t resultado;
    int quantidade;
    bool truncado;
} resposta_cartao_t;

extern QueueHandle_t fila_rfid, fila_botoes, fila_leds;
extern QueueHandle_t fila_cadastro, fila_remocao, fila_consulta, fila_respostas_porta;
extern SemaphoreHandle_t mutex_dados, mutex_nvs;
extern nvs_handle_t banco;
extern uint8_t ultimo_uid[4];
extern bool ultimo_uid_valido;
extern TaskHandle_t handle_leds;

void uid_para_chave(const uint8_t uid[4], char chave[9]);
bool uid_valido(const char *texto);
void registrar_passagem(const uint8_t uid[4], const char *evento);
void registrar_negado(const uint8_t uid[4]);
void rfid_init(void);
bool debounce_atualizar(int pino, debounce_t *b);
void piscar_led(int pino, int vezes);
void acordar_leds(void);
bool porta_amarelo_desejado(void);
// cartoes_modificados requer mutex_nvs; revisao_cartoes e protegida por secao critica.
uint32_t revisao_cartoes(void);
void cartoes_modificados(const uint8_t uid_removido[4]);
bool solicitar_cartao(QueueHandle_t fila, tipo_cartao_t tipo, const uint8_t uid[4], uint32_t revisao);
resposta_cartao_t solicitar_cartao_http(QueueHandle_t fila, tipo_cartao_t tipo,
                                      const uint8_t uid[4], char *lista, size_t capacidade);
void responder_cartao(const comando_cartao_t *c, resposta_cartao_t *r);

void task_rfid(void *pvParameters);
void task_cadastrar(void *pvParameters);
void task_remover(void *pvParameters);
void task_consultar(void *pvParameters);
void task_botoes(void *pvParameters);
void task_leds(void *pvParameters);
void task_porta(void *pvParameters);
#endif
