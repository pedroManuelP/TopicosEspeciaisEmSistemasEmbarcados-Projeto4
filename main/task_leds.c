#include "sistema.h"
#include "driver/gpio.h"

static int led_ativo = -1;
static int transicoes_led;
static bool nivel_led;
static TickType_t tempo_led;

static void iniciar_piscadas(int pino, int vezes)
{
    gpio_set_level(PIN_LED_VERDE, 0);
    gpio_set_level(PIN_LED_VERMELHO, 0);
    led_ativo = pino;
    transicoes_led = vezes * 2 - 1;
    nivel_led = true;
    tempo_led = xTaskGetTickCount();
    gpio_set_level(pino, 1);
}

static void atualizar_leds(void)
{
    if (led_ativo < 0)
        return;
    TickType_t agora = xTaskGetTickCount();

    if (agora - tempo_led >= pdMS_TO_TICKS(200)) {
        tempo_led = agora;
        nivel_led = !nivel_led;
        gpio_set_level(led_ativo, nivel_led);

        if (--transicoes_led <= 0) {
            gpio_set_level(led_ativo, 0);
            led_ativo = -1;
        }
    }
}

void acordar_leds(void)
{
    if (handle_leds) xTaskNotifyGive(handle_leds);
}

void piscar_led(int pino, int vezes)
{
    comando_led_t c = {.pino = pino, .vezes = vezes};
    xQueueOverwrite(fila_leds, &c);
    acordar_leds();
}

void task_leds(void *pvParameters)
{
    (void)pvParameters;
    bool amarelo_anterior = false;
    while (1) {
        // Le o estado atual, nunca uma fila de comandos antigos de destrancamento.
        bool amarelo = porta_amarelo_desejado();
        if (amarelo != amarelo_anterior) {
            gpio_set_level(PIN_LED_AMARELO, amarelo);
            amarelo_anterior = amarelo;
        }
        comando_led_t c;
        if (xQueueReceive(fila_leds, &c, 0) == pdTRUE)
            iniciar_piscadas(c.pino, c.vezes);
        atualizar_leds();
        // Sem sinalizacao ativa, dorme ate receber um novo evento.
        TickType_t espera = (amarelo || led_ativo >= 0) ? PERIODO_10MS : portMAX_DELAY;
        ulTaskNotifyTake(pdTRUE, espera);
    }
}
