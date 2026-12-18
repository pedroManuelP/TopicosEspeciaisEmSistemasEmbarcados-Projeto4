
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_littlefs.h"
#include "sistema.h"
// Configuracoes acrescentadas nas etapas posteriores
#define I2C_SDA 21
#define I2C_SCL 22
#define DS3231_ADDR 0x68
#define WIFI_SSID "Controle_Acesso"
#define WIFI_PASS "Acesso2026"
#define MAX_HISTORICO 50
#define CAMINHO_HISTORICO "/littlefs/historico.csv"
#define MAX_NEGADOS 30
#define CAMINHO_NEGADOS "/littlefs/negados.csv"
#define TEMP_HISTORICO "/littlefs/historico.tmp"
#define TEMP_NEGADOS "/littlefs/negados.tmp"
// Ative SOMENTE para inicializar uma particao nova; depois volte a false.
#define FORMATAR_LITTLEFS_INICIAL false

static const char *TAG = "RFID";
QueueHandle_t fila_rfid, fila_botoes, fila_leds;
QueueHandle_t fila_cadastro, fila_remocao, fila_consulta, fila_respostas_porta;
SemaphoreHandle_t mutex_dados, mutex_nvs;
TaskHandle_t handle_leds;
nvs_handle_t banco;
uint8_t ultimo_uid[4];
bool ultimo_uid_valido;
static SemaphoreHandle_t mutex_rtc, mutex_fs;

// Inicializacao do banco de dados
static void banco_init(void)
{
    esp_err_t erro = nvs_flash_init();

    if (erro == ESP_ERR_NVS_NO_FREE_PAGES ||
        erro == ESP_ERR_NVS_NEW_VERSION_FOUND) {

        // Nao apagar automaticamente: a NVS contem os cartoes autorizados.
        ESP_LOGE(TAG, "NVS precisa de manutencao. Preserve os dados antes de apagar.");
    }

    ESP_ERROR_CHECK(erro);

    ESP_ERROR_CHECK(nvs_open(
        "cartoes",
        NVS_READWRITE,
        &banco
    ));

    ESP_LOGI(TAG, "Banco de dados inicializado");
}

// Converte o UID em uma chave para o banco
void uid_para_chave(
    const uint8_t uid[4],
    char chave[9])
{
    snprintf(chave, 9,
             "%02X%02X%02X%02X",
             uid[0], uid[1],
             uid[2], uid[3]);
}


// Inicializacao dos LEDs e botao
static void gpio_init(void)
{
    gpio_config_t leds = {
        .pin_bit_mask =
            (1ULL << PIN_LED_VERDE) |
            (1ULL << PIN_LED_VERMELHO) |
            (1ULL << PIN_LED_AMARELO),

        .mode = GPIO_MODE_OUTPUT
    };

    ESP_ERROR_CHECK(gpio_config(&leds));

    gpio_config_t botao = {
        .pin_bit_mask = 1ULL << PIN_BOTAO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    // Botoes e reed ligados ao GND, com pull-up interno.
    botao.pin_bit_mask |= (1ULL << PIN_SENSOR_PORTA) | (1ULL << PIN_BOTAO_SAIDA);
    ESP_ERROR_CHECK(gpio_config(&botao));

    gpio_set_level(PIN_LED_VERDE, 0);
    gpio_set_level(PIN_LED_VERMELHO, 0);
    gpio_set_level(PIN_LED_AMARELO, 0);
}


// 2. RTC DS3231 (I2C)

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t rtc_dev;
static bool rtc_disponivel;

static uint8_t bcd_para_dec(uint8_t v)
{
    return (v >> 4) * 10 + (v & 15);
}

static uint8_t dec_para_bcd(uint8_t v)
{
    return ((v / 10) << 4) | (v % 10);
}

static bool data_valida(int a, int m, int d, int h, int min, int s)
{
    static const int dias[] = {31,28,31,30,31,30,31,31,30,31,30,31};

    if (a < 2000 || a > 2099 || m < 1 || m > 12 || d < 1 ||
        h < 0 || h > 23 || min < 0 || min > 59 || s < 0 || s > 59) return false;

    return d <= dias[m - 1] + (m == 2 && a % 4 == 0);
}

static void ds3231_init(void)
{
    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    esp_err_t erro = i2c_new_master_bus(&bus, &i2c_bus);

    if (erro == ESP_OK) {
        i2c_device_config_t dev = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = DS3231_ADDR,
            .scl_speed_hz = 100000
        };
        erro = i2c_master_bus_add_device(i2c_bus, &dev, &rtc_dev);
    }

    if (erro == ESP_OK)
        erro = i2c_master_probe(i2c_bus, DS3231_ADDR, 100);
    rtc_disponivel = erro == ESP_OK;

    if (rtc_disponivel)
        ESP_LOGI("RTC", "DS3231 encontrado");
    else
        ESP_LOGE("RTC", "DS3231 indisponivel: %s", esp_err_to_name(erro));
}

static bool ds3231_ler(struct tm *data)
{
    if (!rtc_disponivel)
        return false;
    uint8_t reg = 0, v[7], status = 0;
    xSemaphoreTake(mutex_rtc, portMAX_DELAY);
    esp_err_t erro = i2c_master_transmit_receive(rtc_dev, &reg, 1, v, 7, 100);

    if (erro == ESP_OK) {
        reg = 0x0F;
        erro = i2c_master_transmit_receive(rtc_dev, &reg, 1, &status, 1, 100);
    }
    xSemaphoreGive(mutex_rtc);

    // OSF indica que a hora nao e confiavel (ex.: primeira utilizacao).
    if (erro != ESP_OK || (status & 0x80))
        return false;
    int h = (v[2] & 0x40) ? bcd_para_dec(v[2] & 0x1F) % 12 + ((v[2] & 0x20) ? 12 : 0)
                          : bcd_para_dec(v[2] & 0x3F);
    int a = 2000 + bcd_para_dec(v[6]);
    int m = bcd_para_dec(v[5] & 0x1F), d = bcd_para_dec(v[4] & 0x3F);
    int min = bcd_para_dec(v[1] & 0x7F), s = bcd_para_dec(v[0] & 0x7F);

    if ((v[5] & 0x80) || !data_valida(a, m, d, h, min, s))
        return false;
    *data = (struct tm) {
        .tm_year = a - 1900,
        .tm_mon = m - 1,
        .tm_mday = d,
        .tm_hour = h,
        .tm_min = min,
        .tm_sec = s,
        .tm_wday = (v[3] & 7) - 1
    };

    return true;
}

static bool ds3231_ajustar(int a, int m, int d, int h, int min, int s)
{
    if (!rtc_disponivel || !data_valida(a, m, d, h, min, s))
        return false;
    struct tm data = {
        .tm_year = a - 1900,
        .tm_mon = m - 1,
        .tm_mday = d,
        .tm_hour = h,
        .tm_min = min,
        .tm_sec = s,
        .tm_isdst = -1
    };

    if (mktime(&data) == (time_t) - 1)
        return false;
    uint8_t v[] = {
        0,
        dec_para_bcd(s),
        dec_para_bcd(min),
        dec_para_bcd(h),
        dec_para_bcd(data.tm_wday + 1),
        dec_para_bcd(d),
        dec_para_bcd(m),
        dec_para_bcd(a - 2000)
    };
    xSemaphoreTake(mutex_rtc, portMAX_DELAY);
    esp_err_t erro = i2c_master_transmit(rtc_dev, v, sizeof(v), 100);

    if (erro == ESP_OK) {
        uint8_t reg = 0x0F, status;
        erro = i2c_master_transmit_receive(rtc_dev, &reg, 1, &status, 1, 100);

        if (erro == ESP_OK) {
            uint8_t ajuste[] = {
                0x0F,
                status & 0x7F
            };
            erro = i2c_master_transmit(rtc_dev, ajuste, sizeof(ajuste), 100);
        }
    }
    xSemaphoreGive(mutex_rtc);

    if (erro == ESP_OK)
        ESP_LOGI("RTC", "Data e hora ajustadas");

    return erro == ESP_OK;
}


// 3. Historico circular (RAM) e arquivo CSV (LittleFS)

typedef struct {
    char uid[9];
    char data[11];
    char hora[9];
    char evento[8];
    bool salvo;
} registro_t;
static registro_t historico[MAX_HISTORICO];
static int total_registros, proximo_registro;
static registro_t historico_negados[MAX_NEGADOS];
static int total_negados, proximo_negado;
static unsigned int falhas_gravacao;
static bool littlefs_disponivel;
static unsigned int entradas_total, saidas_total, pessoas_na_sala;

// Contagem por passagem, sem manter uma lista de pessoas presentes.
// Chamador possui mutex_dados, ou estamos na inicializacao.
static void contabilizar_passagem(const char *evento)
{
    if (strcmp(evento, "ENTRADA") == 0) {
        entradas_total++;
        pessoas_na_sala++;
    } else if (strcmp(evento, "SAIDA") == 0) {
        saidas_total++;
        if (pessoas_na_sala > 0)
            pessoas_na_sala--;
    }
}

static void adicionar_ram(const registro_t *r)
{
    // Chamador possui mutex_dados, ou estamos na inicializacao.
    historico[proximo_registro] = *r;
    proximo_registro = (proximo_registro + 1) % MAX_HISTORICO;

    if (total_registros < MAX_HISTORICO)
        total_registros++;
}

static void littlefs_init(void)
{
    esp_vfs_littlefs_conf_t config = {
        .base_path = "/littlefs",
        .partition_label = "littlefs",
        .format_if_mount_failed = FORMATAR_LITTLEFS_INICIAL,
        .dont_mount = false
    };
    esp_err_t erro = esp_vfs_littlefs_register(&config);

    if (erro != ESP_OK) {
        ESP_LOGE(
            "LITTLEFS",
            "Falha ao montar: %s. Confira a particao e a inicializacao.",
            esp_err_to_name(erro));
        return;
    }
    FILE *f = fopen(CAMINHO_HISTORICO, "a+");

    if (!f) {
        ESP_LOGE("LITTLEFS", "Falha ao abrir CSV: %d", errno);
        return;
    }
    bool ok = fseek(f, 0, SEEK_END) == 0;
    long tamanho = ok ? ftell(f) : -1;

    if (tamanho == 0)
        ok = fprintf(f, "UID,Data,Hora,Evento\n") > 0;
    else if (tamanho > 0) {

        // Se uma gravacao anterior foi interrompida, encerra a ultima linha.
        ok = fseek(f, -1, SEEK_END) == 0;
        int ultimo = ok ? fgetc(f) : EOF;

        if (ultimo == EOF)
            ok = false;
        else if (ultimo != '\n')
            ok = fseek(f, 0, SEEK_END) == 0 && fputc('\n', f) != EOF;
    } else ok = false;

    if (fclose(f) != 0)
        ok = false;
    littlefs_disponivel = ok;
    size_t total = 0, usado = 0;

    if (ok && esp_littlefs_info("littlefs", &total, &usado) == ESP_OK)
        ESP_LOGI(
            "LITTLEFS",
            "Total: %u bytes; usado: %u bytes",
            (unsigned)total,
            (unsigned)usado);

    if (!ok)
        ESP_LOGE("LITTLEFS", "Falha ao preparar historico");
}

bool uid_valido(const char *s)
{
    return strlen(s) == 8 && strspn(s, "0123456789ABCDEFabcdef") == 8;
}

static void carregar_historico(void)
{
    if (!littlefs_disponivel)
        return;
    FILE *f = fopen(CAMINHO_HISTORICO, "r");

    if (!f) {
        ESP_LOGE("HISTORICO", "Falha ao recuperar CSV");
        return;
    }
    char linha[128];
    unsigned int linhas = 0, carregados = 0;

    while (fgets(linha, sizeof(linha), f)) {

        if (++linhas % 128 == 0)
            vTaskDelay(1);

        if (!strchr(linha, '\n')) {
            int c;

            while ((c = fgetc(f)) != '\n' && c != EOF) {
            }
            continue;
        }
        registro_t r = {0};
        int n = 0;

        if (sscanf(linha, "%8[^,],%10[^,],%8[^,],%7[^\r\n]%n",
                   r.uid, r.data, r.hora, r.evento, &n) != 4) continue;

        if (linha[n] != '\n' && !(linha[n] == '\r' && linha[n + 1] == '\n'))
            continue;

        if ((!uid_valido(r.uid) && !(strcmp(r.uid, "SEM_UID") == 0 && strcmp(r.evento, "SAIDA") == 0)) ||
            strlen(r.data) != 10 || strlen(r.hora) != 8 ||
            strspn(r.data, "0123456789/-") != 10 || strspn(r.hora, "0123456789:-") != 8 ||
            (strcmp(r.evento, "ENTRADA") && strcmp(r.evento, "SAIDA"))) continue;
        r.salvo = true;
        adicionar_ram(&r);
        contabilizar_passagem(r.evento);
        carregados++;
    }

    if (ferror(f))
        ESP_LOGE("HISTORICO", "Erro de leitura do CSV");
    fclose(f);
    ESP_LOGI(
        "HISTORICO",
        "%u registros no CSV; %d na RAM",
        carregados,
        total_registros);
}

// Historico separado: sobrescreve o registro mais antigo ao atingir 30 tentativas.
// Chamador possui mutex_dados, ou estamos na inicializacao.
static void adicionar_negado_ram(const registro_t *r)
{
    historico_negados[proximo_negado] = *r;
    proximo_negado = (proximo_negado + 1) % MAX_NEGADOS;
    if (total_negados < MAX_NEGADOS)
        total_negados++;
}

static void carregar_negados(void)
{
    if (!littlefs_disponivel)
        return;
    FILE *f = fopen(CAMINHO_NEGADOS, "r");
    if (!f) {
        if (errno != ENOENT)
            ESP_LOGE("HISTORICO", "Falha ao recuperar negados: %d", errno);
        return;
    }
    char linha[128];
    while (fgets(linha, sizeof(linha), f)) {
        if (!strchr(linha, '\n')) {
            int c;
            while ((c = fgetc(f)) != '\n' && c != EOF) {
            }
            continue;
        }
        registro_t r = {0};
        int n = 0;
        if (sscanf(linha, "%8[^,],%10[^,],%8[^,],%7[^\r\n]%n",
                   r.uid, r.data, r.hora, r.evento, &n) != 4) continue;
        if (linha[n] != '\n' && !(linha[n] == '\r' && linha[n + 1] == '\n'))
            continue;
        if (!uid_valido(r.uid) || strlen(r.data) != 10 || strlen(r.hora) != 8 ||
            strspn(r.data, "0123456789/-") != 10 || strspn(r.hora, "0123456789:-") != 8 ||
            strcmp(r.evento, "NEGADO") != 0) continue;
        r.salvo = true;
        adicionar_negado_ram(&r);
    }
    if (ferror(f))
        ESP_LOGE("HISTORICO", "Erro de leitura dos negados");
    fclose(f);
}

// Grava em arquivo temporario antes de substituir o CSV anterior.
// Chamador possui mutex_fs; para ler o vetor de negados, tambem mutex_dados.
static bool substituir_csv(const char *caminho, const char *temporario,
                           const registro_t *registros, int capacidade,
                           int total, int proximo)
{
    if (!littlefs_disponivel)
        return false;
    FILE *f = fopen(temporario, "w");
    if (!f)
        return false;
    bool ok = fprintf(f, "UID,Data,Hora,Evento\n") > 0;
    for (int i = 0; i < total && ok; i++) {
        const registro_t *r = &registros[(proximo - total + i + capacidade) % capacidade];
        ok = fprintf(f, "%s,%s,%s,%s\n", r->uid, r->data, r->hora, r->evento) > 0;
    }
    if (fclose(f) != 0)
        ok = false;
    if (ok)
        ok = rename(temporario, caminho) == 0;
    if (!ok)
        remove(temporario);
    return ok;
}

// Chamador possui mutex_fs ate concluir a atualizacao dos dados em RAM.
static bool salvar_registro_csv(const registro_t *r)
{
    if (!littlefs_disponivel)
        return false;
    FILE *f = fopen(CAMINHO_HISTORICO, "a");
    bool ok = false;

    if (f) {
        ok = fprintf(f, "%s,%s,%s,%s\n", r->uid, r->data, r->hora, r->evento) > 0;

        if (fclose(f) != 0)
            ok = false;
    }
    return ok;
}

void registrar_passagem(const uint8_t uid[4], const char *evento)
{
    registro_t r = {0};
    struct tm momento;
    if (uid)
        uid_para_chave(uid, r.uid);
    else
        strcpy(r.uid, "SEM_UID");

    if (ds3231_ler(&momento)) {
        strftime(r.data, sizeof(r.data), "%d/%m/%Y", &momento);
        strftime(r.hora, sizeof(r.hora), "%H:%M:%S", &momento);
    } else {
        strcpy(r.data, "--/--/----");
        strcpy(r.hora, "--:--:--");
    }
    snprintf(r.evento, sizeof(r.evento), "%s", evento);
    // Mantem a gravacao e a contagem juntas em relacao a limpeza pelo servidor.
    xSemaphoreTake(mutex_fs, portMAX_DELAY);
    r.salvo = salvar_registro_csv(&r);
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    adicionar_ram(&r);
    contabilizar_passagem(r.evento);
    unsigned int presentes = pessoas_na_sala, entradas = entradas_total;

    if (!r.salvo)
        falhas_gravacao++;
    xSemaphoreGive(mutex_dados);
    xSemaphoreGive(mutex_fs);
    ESP_LOGI("PASSAGEM", "%s | UID: %s | %s | %s", r.evento, r.uid, r.data, r.hora);
    ESP_LOGI("PASSAGEM", "Entradas: %u | Pessoas na sala: %u", entradas, presentes);

    if (!r.salvo)
        ESP_LOGE("HISTORICO", "Registro apenas na RAM; confira LittleFS");
}

// Registra apenas acessos negados, sem alterar a contagem de pessoas.
void registrar_negado(const uint8_t uid[4])
{
    registro_t r = {0};
    struct tm momento;
    uid_para_chave(uid, r.uid);
    strcpy(r.evento, "NEGADO");
    if (ds3231_ler(&momento)) {
        strftime(r.data, sizeof(r.data), "%d/%m/%Y", &momento);
        strftime(r.hora, sizeof(r.hora), "%H:%M:%S", &momento);
    } else {
        strcpy(r.data, "--/--/----");
        strcpy(r.hora, "--:--:--");
    }
    xSemaphoreTake(mutex_fs, portMAX_DELAY);
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    adicionar_negado_ram(&r);
    bool ok = substituir_csv(CAMINHO_NEGADOS, TEMP_NEGADOS, historico_negados,
                             MAX_NEGADOS, total_negados, proximo_negado);
    if (ok) {
        for (int i = 0; i < total_negados; i++)
            historico_negados[i].salvo = true;
    } else {
        falhas_gravacao++;
    }
    xSemaphoreGive(mutex_dados);
    xSemaphoreGive(mutex_fs);
    if (!ok)
        ESP_LOGE("HISTORICO", "Negado registrado apenas na RAM");
}



// 5. Wi-Fi Access Point 

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)data;

    if (base != WIFI_EVENT)
        return;

    if (id == WIFI_EVENT_AP_START)
        ESP_LOGI("WIFI", "Rede Wi-Fi iniciada");
    else if (id == WIFI_EVENT_AP_STACONNECTED)
        ESP_LOGI("WIFI", "Dispositivo conectado");
    else if (id == WIFI_EVENT_AP_STADISCONNECTED)
        ESP_LOGI("WIFI", "Dispositivo desconectado");
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap = esp_netif_create_default_wifi_ap();

    if (!ap)
        ESP_ERROR_CHECK(ESP_FAIL);
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    wifi_config_t config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = sizeof(WIFI_SSID) - 1,
            .password = WIFI_PASS,
            .channel = 1,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .beacon_interval = 100
        }
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI("WIFI", "Rede: %s | http://192.168.4.1", WIFI_SSID);
}


// 6. HTML/CSS/JavaScript incorporados no firmware

static const char pagina_html[] =
"<!DOCTYPE html>"
"\n"
"<html lang=\"pt-BR\">"
"<head>"
"<meta charset=\"UTF-8\">"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
"<title>Controle de Acesso</title>"
"\n"
"<style>\n"
"*{"
    "box-sizing:border-box"
"}"

"body{"
    "font-family:Arial,sans-serif;"
    "background:#eee;"
    "margin:0;"
    "padding:15px;"
    "color:#243b55"
"}"

"header,section{"
    "max-width:800px;"
    "margin:0 auto 15px;"
    "padding:20px;"
    "border-radius:10px"
"}"

"header{"
    "background:#243b55;"
    "color:white;"
    "text-align:center"
"}"

"section{"
    "background:white"
"}"

"h1,h2{"
    "margin-top:0"
"}"

"button,a.download{"
    "border:0;"
    "border-radius:5px;"
    "background:#243b55;"
    "color:white;"
    "padding:12px;"
    "margin:5px 0;"
    "cursor:pointer;"
    "font-size:14px"
"}"

"a.download{"
    "display:block;"
    "text-align:center;"
    "text-decoration:none"
"}"

"button.cadastrar{"
    "background:#15803d"
"}"

"button.remover{"
    "background:#b91c1c"
"}"

"input{"
    "padding:12px;"
    "border:1px solid #aaa;"
    "border-radius:5px;"
    "max-width:100%;"
    "font-size:16px"
"}"

"table{"
    "width:100%;"
    "border-collapse:collapse"
"}"

"th,td{"
    "padding:8px;"
    "border-bottom:1px solid #ddd;"
    "text-align:center"
"}"

"th{"
    "background:#243b55;"
    "color:white"
"}"

".verde{"
    "color:#15803d"
"}"

".vermelho{"
    "color:#b91c1c"
"}"

".saida{"
    "color:#2563eb"
"}"

".rolagem{"
    "overflow-x:auto"
"}"

"#hora{"
    "font-size:36px;"
    "font-weight:bold;"
    "margin:0"
"}"

"#mensagem{"
    "min-height:1.2em"
"}"
"\n"
"</style>"
"</head>"
"<body>"
"\n"
"<header>"
"<h1>Controle de Acesso</h1>"
"<p>ESP32 - RFID</p>"
"<p id=\"conexao\">Conectando...</p>"
"</header>"
"\n"
"<section>"
"<h2>Relógio DS3231</h2>"
"<p id=\"hora\">--:--:--</p>"
"<p id=\"data\">--/--/----</p>"
"<p id=\"rtc_status\">"
"</p>"
"<button onclick=\"sincronizarRTC()\">Sincronizar data e hora</button>"
"</section>"
"\n"
"<section>"
"<h2>Último cartão identificado</h2>"
"<h2 id=\"uid\">Nenhum cartão</h2>"
"<p id=\"autorizacao\">Aguardando leitura</p>"
"<button class=\"cadastrar\" onclick=\"cadastrar(ultimoUID)\">Cadastrar último cartão</button>"
"</section>"
"\n"
"<section>"
"<h2>Cartões cadastrados</h2>"
"<p>"
"Total: "
"<strong id=\"quantidade\">0</strong>"
"</p>"
"<input id=\"novo_uid\" maxlength=\"8\" placeholder=\"UID de 8 caracteres\">"
"<button class=\"cadastrar\" onclick=\"cadastrar(el('novo_uid').value)\">Cadastrar cartão</button>"
"<p id=\"mensagem\" role=\"status\">"
"</p>"
"<div class=\"rolagem\">"
"<table>"
"<thead>"
"<tr>"
"<th>UID</th>"
"<th>Situação</th>"
"<th>Ação</th>"
"</tr>"
"</thead>"
"<tbody id=\"lista\">"
"</tbody>"
"</table>"
"</div>"
"<p id=\"aviso\">"
"</p>"
"</section>"
"\n"
"<section>"
"<h2>Contagem de pessoas</h2>"
"<p>Total de entradas: <strong id=\"entradas_total\">0</strong></p>"
"<p>Total de saídas: <strong id=\"saidas_total\">0</strong></p>"
"<p>Pessoas na sala (estimativa): <strong id=\"pessoas_na_sala\">0</strong></p>"
"</section>"
"<section>"
"<h2>Histórico de acessos</h2>"
"<p id=\"fs_status\">"
"</p>"
"<div class=\"rolagem\">"
"<table>"
"<thead>"
"<tr>"
"<th>UID</th>"
"<th>Data</th>"
"<th>Hora</th>"
"<th>Evento</th>"
"<th>Salvo</th>"
"</tr>"
"</thead>"
"<tbody id=\"historico\">"
"</tbody>"
"</table>"
"</div>"
"<p id=\"historico_aviso\">"
"</p>"
"<a class=\"download\" href=\"/download\" download=\"historico.csv\">Baixar histórico completo (CSV)</a>"
"<button onclick=\"atualizar()\">Atualizar dados</button>"
"</section>"
"<section>"
"<h2>Histórico de acessos negados</h2>"
"<div class=\"rolagem\"><table><thead><tr>"
"<th>UID</th><th>Data</th><th>Hora</th><th>Salvo</th>"
"</tr></thead><tbody id=\"negados\"></tbody></table></div>"
"<p id=\"negados_aviso\"></p>"
"</section>"
"<section>"
"<h2>Limpar históricos</h2>"
"<p>Apaga entradas, saídas e tentativas negadas e zera a contagem de pessoas. Os cartões cadastrados permanecem autorizados.</p>"
"<button class=\"remover\" onclick=\"limparHistoricos()\">Apagar todos os históricos</button>"
"<p id=\"limpeza_msg\" role=\"status\"></p>"
"</section>"
"\n"
"<script>\n"
"const el=id=>document.getElementById(id);"
"\nlet ultimoUID='', atualizando=false, alterando=false;"
"\nasync function consultar(url){"
    "const r=await fetch(url,{"
        "cache:'no-store'"
    "});"
    "if(!r.ok)throw new Error('Falha HTTP: '+r.status);"
    "return r.json()"

"}\nasync function enviar(url,dados){"
    "const r=await fetch(url,{"
        "method:'POST',headers:{"
            "'Content-Type':'text/plain'"
        "},body:dados"
    "});"
    "const t=await r.text();"
    "if(!r.ok)throw new Error(t);"
    "return t"

"}\nasync function comando(url,dados){"
    "if(alterando)return;"
    "alterando=true;"
    "try{"
        "el('mensagem').textContent=await enviar(url,dados)"
    "}catch(e){"
        "el('mensagem').textContent=e.message"
    "}finally{"
        "alterando=false;"
        "await atualizar()"
    "}"

"}\nasync function limparHistoricos(){"
    "if(alterando)return;"
    "if(!confirm('Apagar todos os históricos e zerar os contadores? Os cartões cadastrados serão mantidos.'))return;"
    "alterando=true;"
    "try{"
        "while(atualizando)await new Promise(resolve=>setTimeout(resolve,30));"
        "el('limpeza_msg').textContent=await enviar('/limpar_historicos','LIMPAR');"
    "}catch(e){"
        "el('limpeza_msg').textContent=e.message;"
    "}finally{"
        "alterando=false;"
        "await atualizar();"
    "}"
"}\nfunction cadastrar(uid){"
    "uid=uid.trim().toUpperCase();"
    "if(!/^[0-9A-F]{8}$/.test(uid)){"
        "alert('Informe um UID válido de 8 caracteres.');"
        "return"
    "}comando('/cadastro',uid)"

"}\nfunction remover(uid){"
    "if(confirm('Remover cartão '+uid+'?'))comando('/remocao',uid)"

"}\nfunction sincronizarRTC(){"
    "const d=new Date(), p=n=>String(n).padStart(2,'0');"
    "comando('/rtc',d.getFullYear()+'-'+p(d.getMonth()+1)+'-'+p(d.getDate())+' '+p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds()))"

"}\nasync function atualizar(){"
    "if(atualizando||alterando)return;"
    "atualizando=true;"
    "try{"
        "\nconst rtc=await consultar('/rtc');"
        "el('hora').textContent=rtc.hora;"
        "el('data').textContent=rtc.data;"
        "el('rtc_status').textContent=rtc.valido?'Relógio funcionando':'Verifique ou sincronize o RTC';"
        "\nconst s=await consultar('/status');"
        "ultimoUID=s.valido?s.uid:'';"
        "el('entradas_total').textContent=s.entradas;"
        "el('saidas_total').textContent=s.saidas;"
        "el('pessoas_na_sala').textContent=s.pessoas;"
        "el('uid').textContent=ultimoUID||'Nenhum cartão';"
        "el('autorizacao').textContent=!s.valido?'Aguardando leitura':s.autorizado?'Cartão autorizado':'Cartão não autorizado';"
        "el('autorizacao').className=!s.valido?'':s.autorizado?'verde':'vermelho';"
        "el('fs_status').textContent=(s.littlefs?'LittleFS disponível':'LittleFS indisponível: histórico apenas na RAM')+(s.falhas?' | Falhas de gravação desde a inicialização: '+s.falhas:'');"
        "el('fs_status').className=s.littlefs&&!s.falhas?'verde':'vermelho';"
        "\nconst c=await consultar('/cartoes');"
        "el('quantidade').textContent=c.quantidade;"
        "el('aviso').textContent=c.truncado?'Lista parcialmente exibida':'';"
        "const lista=el('lista');"
        "lista.replaceChildren();"
        "c.cartoes.forEach(uid=>{"
            "const linha=lista.insertRow();"
            "linha.insertCell().textContent=uid;"
            "const situacao=linha.insertCell();"
            "situacao.textContent='Autorizado';"
            "situacao.className='verde';"
            "const b=document.createElement('button');"
            "b.textContent='Remover';"
            "b.className='remover';"
            "b.onclick=()=>remover(uid);"
            "linha.insertCell().appendChild(b)"
        "});"
        "\nconst h=await consultar('/historico');"
        "const tabela=el('historico');"
        "tabela.replaceChildren();"
        "h.forEach(r=>{"
            "const linha=tabela.insertRow();"
            "[r.uid==='SEM_UID'?'Sem identificação':r.uid,r.data,r.hora].forEach(v=>linha.insertCell().textContent=v);"
            "const ev=linha.insertCell();"
            "ev.textContent=r.evento==='SAIDA'?'SAÍDA':r.evento;"
            "ev.className=r.evento==='ENTRADA'?'verde':'saida';"
            "linha.insertCell().textContent=r.salvo?'Sim':'Só RAM'"
        "});"
        "el('historico_aviso').textContent=h.length?'Últimos '+h.length+' registros (mais recentes primeiro)':'Nenhuma passagem registrada';"
        "\nconst negados=await consultar('/negados');"
        "const tabelaNegados=el('negados');"
        "tabelaNegados.replaceChildren();"
        "negados.forEach(r=>{"
            "const linha=tabelaNegados.insertRow();"
            "[r.uid,r.data,r.hora,r.salvo?'Sim':'Só RAM'].forEach(v=>linha.insertCell().textContent=v);"
            "linha.cells[0].className='vermelho';"
        "});"
        "el('negados_aviso').textContent=negados.length?'Últimas '+negados.length+' de até 30 tentativas (mais recentes primeiro)':'Nenhuma tentativa negada';"
        "el('conexao').textContent='Sistema Online';"
        "\n"
    "}catch(e){"
        "el('conexao').textContent='Falha de comunicação'"
    "}finally{"
        "atualizando=false"
    "}"
"}\natualizar();"
"setInterval(atualizar,2000);"
"\n"
"</script>"
"</body>"
"</html>"
"\n";


// 7. HTTP: consultas GET e comandos POST

static esp_err_t pagina_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    return httpd_resp_sendstr(req, pagina_html);
}

static void json_headers(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t cartoes_get_handler(httpd_req_t *req)
{
    char lista[2048] = "", resposta[2200];
    resposta_cartao_t r = solicitar_cartao_http(fila_consulta, CONSULTA_LISTA, NULL, lista, sizeof(lista));
    if (r.resultado != CARTAO_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Erro ao consultar NVS");
    snprintf(resposta, sizeof(resposta), "{\"quantidade\":%d,\"truncado\":%s,\"cartoes\":[%s]}",
             r.quantidade, r.truncado ? "true" : "false", lista);
    json_headers(req);
    return httpd_resp_sendstr(req, resposta);
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    char uid[9] = "", resposta[320];
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    bool valido = ultimo_uid_valido;
    uint8_t copia_uid[4];
    memcpy(copia_uid, ultimo_uid, 4);
    if (valido)
        uid_para_chave(copia_uid, uid);
    unsigned int falhas = falhas_gravacao;
    unsigned int entradas = entradas_total, saidas = saidas_total, pessoas = pessoas_na_sala;
    xSemaphoreGive(mutex_dados);
    bool autorizado = valido && solicitar_cartao_http(fila_consulta, CONSULTA_HTTP, copia_uid, NULL, 0).resultado == CARTAO_OK;
    snprintf(resposta, sizeof(resposta), "{\"uid\":\"%s\",\"valido\":%s,\"autorizado\":%s,\"littlefs\":%s,\"falhas\":%u,\"entradas\":%u,\"saidas\":%u,\"pessoas\":%u}",
        uid, valido ? "true" : "false", autorizado ? "true" : "false", littlefs_disponivel ? "true" : "false", falhas, entradas, saidas, pessoas);
    json_headers(req);

    return httpd_resp_sendstr(req, resposta);
}

static bool receber_post(httpd_req_t *req, char *buf, size_t cap)
{
    if (!req->content_len || req->content_len >= cap)
        return false;
    size_t pos = 0;

    while (pos < req->content_len) {
        int n = httpd_req_recv(req, buf + pos, req->content_len - pos);

        if (n <= 0)
            return false;
        pos += (size_t)n;
    }

    if (memchr(buf, '\0', pos))
        return false;
    buf[pos] = '\0';

    return true;
}

static bool texto_para_uid(const char *texto, uint8_t uid[4])
{
    if (!uid_valido(texto))
        return false;

    for (int i = 0; i < 4; i++) {
        char par[] = {
            texto[2*i],
            texto[2*i + 1],
            0
        };
        uid[i] = (uint8_t)strtoul(par, NULL, 16);
    }

    return true;
}

static esp_err_t cadastro_post_handler(httpd_req_t *req)
{
    char texto[16];
    uint8_t uid[4];

    if (!receber_post(req, texto, sizeof(texto)) || !texto_para_uid(texto, uid))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "UID invalido");
    bool ok = solicitar_cartao_http(fila_cadastro, CADASTRO_HTTP, uid, NULL, 0).resultado == CARTAO_OK;

    if (!ok)
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Falha no cadastro");

    return httpd_resp_sendstr(req, "Cartao cadastrado");
}

static esp_err_t remocao_post_handler(httpd_req_t *req)
{
    char texto[16];
    uint8_t uid[4];

    if (!receber_post(req, texto, sizeof(texto)) || !texto_para_uid(texto, uid))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "UID invalido");
    resposta_cartao_t r = solicitar_cartao_http(fila_remocao, REMOCAO_HTTP, uid, NULL, 0);
    bool existe = r.resultado != CARTAO_AUSENTE;
    bool ok = r.resultado == CARTAO_OK;

    if (!existe)
        return httpd_resp_send_err(
            req,
            HTTPD_404_NOT_FOUND,
            "Cartao nao cadastrado");

    if (!ok)
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Falha na remocao");

    return httpd_resp_sendstr(req, "Cartao removido");
}

static esp_err_t rtc_get_handler(httpd_req_t *req)
{
    struct tm momento;
    char data[11] = "--/--/----", hora[9] = "--:--:--", resposta[128];
    bool valido = ds3231_ler(&momento);

    if (valido) {
        strftime(data, sizeof(data), "%d/%m/%Y", &momento);
        strftime(hora, sizeof(hora), "%H:%M:%S", &momento);
    }
    snprintf(
        resposta,
        sizeof(resposta),
        "{\"valido\":%s,\"data\":\"%s\",\"hora\":\"%s\"}",
        valido ? "true" : "false",
        data,
        hora);
    json_headers(req);

    return httpd_resp_sendstr(req, resposta);
}

static esp_err_t rtc_post_handler(httpd_req_t *req)
{
    char texto[40], extra;
    int a, m, d, h, min, s;

    if (!receber_post(req, texto, sizeof(texto)) || strlen(texto) != 19 ||
        sscanf(texto, "%4d-%2d-%2d %2d:%2d:%2d%c", &a, &m, &d, &h, &min, &s, &extra) != 6 ||
        !data_valida(a, m, d, h, min, s))

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Data ou hora invalida");

    if (!ds3231_ajustar(a, m, d, h, min, s))
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Verifique o DS3231");

    return httpd_resp_sendstr(req, "Relogio sincronizado");
}

static esp_err_t historico_get_handler(httpd_req_t *req)
{
    registro_t copia[MAX_HISTORICO];
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    int n = total_registros;

    for (int i = 0; i < n; i++)
        copia[i] = historico[(proximo_registro - 1 - i + MAX_HISTORICO) % MAX_HISTORICO];
    xSemaphoreGive(mutex_dados);
    json_headers(req);
    esp_err_t erro = httpd_resp_sendstr_chunk(req, "[");

    for (int i = 0; i < n && erro == ESP_OK; i++) {
        char item[180];
        snprintf(item, sizeof(item), "%s{\"uid\":\"%s\",\"data\":\"%s\",\"hora\":\"%s\",\"evento\":\"%s\",\"salvo\":%s}",
                 i ? "," : "", copia[i].uid, copia[i].data, copia[i].hora, copia[i].evento, copia[i].salvo ? "true" : "false");
        erro = httpd_resp_sendstr_chunk(req, item);
    }

    if (erro == ESP_OK)
        erro = httpd_resp_sendstr_chunk(req, "]");

    if (erro == ESP_OK)
        erro = httpd_resp_send_chunk(req, NULL, 0);

    return erro;
}

static esp_err_t negados_get_handler(httpd_req_t *req)
{
    registro_t copia[MAX_NEGADOS];
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    int n = total_negados;
    for (int i = 0; i < n; i++)
        copia[i] = historico_negados[(proximo_negado - 1 - i + MAX_NEGADOS) % MAX_NEGADOS];
    xSemaphoreGive(mutex_dados);
    json_headers(req);
    esp_err_t erro = httpd_resp_sendstr_chunk(req, "[");
    for (int i = 0; i < n && erro == ESP_OK; i++) {
        char item[160];
        snprintf(item, sizeof(item), "%s{\"uid\":\"%s\",\"data\":\"%s\",\"hora\":\"%s\",\"salvo\":%s}",
                 i ? "," : "", copia[i].uid, copia[i].data, copia[i].hora, copia[i].salvo ? "true" : "false");
        erro = httpd_resp_sendstr_chunk(req, item);
    }
    if (erro == ESP_OK)
        erro = httpd_resp_sendstr_chunk(req, "]");
    if (erro == ESP_OK)
        erro = httpd_resp_send_chunk(req, NULL, 0);
    return erro;
}

// Limpa os arquivos e seus respectivos dados em RAM sem apagar a NVS.
static esp_err_t limpar_historicos_post_handler(httpd_req_t *req)
{
    char texto[16];
    if (!receber_post(req, texto, sizeof(texto)) || strcmp(texto, "LIMPAR") != 0)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Comando invalido");

    xSemaphoreTake(mutex_fs, portMAX_DELAY);
    xSemaphoreTake(mutex_dados, portMAX_DELAY);
    bool passagens_ok = substituir_csv(CAMINHO_HISTORICO, TEMP_HISTORICO, NULL, 1, 0, 0);
    bool negados_ok = substituir_csv(CAMINHO_NEGADOS, TEMP_NEGADOS, NULL, 1, 0, 0);
    if (passagens_ok) {
        memset(historico, 0, sizeof(historico));
        total_registros = proximo_registro = 0;
        entradas_total = saidas_total = pessoas_na_sala = 0;
    }
    if (negados_ok) {
        memset(historico_negados, 0, sizeof(historico_negados));
        total_negados = proximo_negado = 0;
    }
    if (passagens_ok && negados_ok) {
        ultimo_uid_valido = false;
        memset(ultimo_uid, 0, sizeof(ultimo_uid));
    }
    xSemaphoreGive(mutex_dados);
    xSemaphoreGive(mutex_fs);

    if (!passagens_ok || !negados_ok) {
        ESP_LOGE("HISTORICO", "Falha na limpeza: passagens=%d, negados=%d", passagens_ok, negados_ok);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
            passagens_ok ? "Passagens apagadas, mas falha ao apagar negados" :
            negados_ok ? "Negados apagados, mas falha ao apagar passagens" :
            "Falha ao apagar historicos; confira o LittleFS");
    }
    ESP_LOGI("HISTORICO", "Historicos apagados e contadores zerados");
    return httpd_resp_sendstr(req, "Historicos apagados e contadores zerados. Cartoes cadastrados mantidos.");
}

static esp_err_t download_get_handler(httpd_req_t *req)
{
    if (!littlefs_disponivel)
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "LittleFS indisponivel");
    xSemaphoreTake(mutex_fs, portMAX_DELAY);
    FILE *f = fopen(CAMINHO_HISTORICO, "r");
    long restante = -1;

    if (f && fseek(f, 0, SEEK_END) == 0) {
        restante = ftell(f);

        if (fseek(f, 0, SEEK_SET) != 0)
            restante = -1;
    }
    xSemaphoreGive(mutex_fs);

    if (!f)
        return httpd_resp_send_err(
            req,
            HTTPD_404_NOT_FOUND,
            "Historico nao encontrado");

    if (restante < 0) {
        xSemaphoreTake(mutex_fs, portMAX_DELAY);
        fclose(f);
        xSemaphoreGive(mutex_fs);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Erro ao consultar CSV");
    }
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=historico.csv");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char buffer[1024];
    esp_err_t erro = ESP_OK;

    // Limita o download ao tamanho do arquivo no inicio da requisicao.
    while (restante > 0 && erro == ESP_OK) {
        size_t limite = restante > (long)sizeof(buffer) ? sizeof(buffer) : (size_t)restante;
        xSemaphoreTake(mutex_fs, portMAX_DELAY);
        size_t n = fread(buffer, 1, limite, f);
        xSemaphoreGive(mutex_fs);

        if (!n) {
            erro = ESP_FAIL;
            break;
        }
        erro = httpd_resp_send_chunk(req, buffer, n);
        restante -= (long)n;
    }
    xSemaphoreTake(mutex_fs, portMAX_DELAY);
    fclose(f);
    xSemaphoreGive(mutex_fs);

    if (erro == ESP_OK)
        erro = httpd_resp_send_chunk(req, NULL, 0);

    return erro;
}

static void servidor_http_init(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 10240;
    config.core_id = 0;
    config.max_uri_handlers = 12;
    httpd_handle_t servidor = NULL;
    ESP_ERROR_CHECK(httpd_start(&servidor, &config));
    const httpd_uri_t rotas[] = {
        {
            .uri = "/",
            .method = HTTP_GET,
            .handler = pagina_get_handler
        },
        {
            .uri = "/cartoes",
            .method = HTTP_GET,
            .handler = cartoes_get_handler
        },
        {
            .uri = "/status",
            .method = HTTP_GET,
            .handler = status_get_handler
        },
        {
            .uri = "/cadastro",
            .method = HTTP_POST,
            .handler = cadastro_post_handler
        },
        {
            .uri = "/remocao",
            .method = HTTP_POST,
            .handler = remocao_post_handler
        },
        {
            .uri = "/rtc",
            .method = HTTP_GET,
            .handler = rtc_get_handler
        },
        {
            .uri = "/rtc",
            .method = HTTP_POST,
            .handler = rtc_post_handler
        },
        {
            .uri = "/historico",
            .method = HTTP_GET,
            .handler = historico_get_handler
        },
        {
            .uri = "/negados",
            .method = HTTP_GET,
            .handler = negados_get_handler
        },
        {
            .uri = "/limpar_historicos",
            .method = HTTP_POST,
            .handler = limpar_historicos_post_handler
        },
        {
            .uri = "/download",
            .method = HTTP_GET,
            .handler = download_get_handler
        }
    };

    for (size_t i = 0; i < sizeof(rotas) / sizeof(rotas[0]); i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(servidor, &rotas[i]));
    ESP_LOGI("HTTP", "Servidor iniciado: http://192.168.4.1");
}


// Comunicacao entre as tasks: solicitações com copia do UID

bool solicitar_cartao(QueueHandle_t fila, tipo_cartao_t tipo, const uint8_t uid[4], uint32_t revisao)
{
    comando_cartao_t c = {.tipo = tipo, .revisao = revisao, .retorno = fila_respostas_porta};
    memcpy(c.uid, uid, 4);
    // A task da porta nunca espera pela NVS nem por espaco na fila.
    return xQueueSend(fila, &c, 0) == pdTRUE;
}

resposta_cartao_t solicitar_cartao_http(QueueHandle_t fila, tipo_cartao_t tipo,
                                      const uint8_t uid[4], char *lista, size_t capacidade)
{
    resposta_cartao_t r = {.tipo = tipo, .resultado = CARTAO_ERRO};
    QueueHandle_t retorno = xQueueCreate(1, sizeof(r));
    if (!retorno) return r;
    comando_cartao_t c = {.tipo = tipo, .retorno = retorno, .lista = lista, .capacidade = capacidade};
    if (uid) memcpy(c.uid, uid, 4);
    // Nao manter nenhum mutex ao esperar; o buffer HTTP vive ate a resposta.
    if (xQueueSend(fila, &c, pdMS_TO_TICKS(500)) == pdTRUE)
        xQueueReceive(retorno, &r, portMAX_DELAY);
    vQueueDelete(retorno);
    return r;
}

void responder_cartao(const comando_cartao_t *c, resposta_cartao_t *r)
{
    r->tipo = c->tipo;
    memcpy(r->uid, c->uid, 4);
    // O worker ja soltou mutex_nvs antes de enviar a resposta.
    xQueueSend(c->retorno, r, portMAX_DELAY);
}


// Programa principal: inicializacao e criacao das sete tasks

void app_main(void)
{
    ESP_LOGI(TAG, "Iniciando sistema de acesso");
    gpio_init();
    banco_init();
    rfid_init();

    // Mutexes: dados em RAM, banco NVS, RTC e arquivos.
    mutex_dados = xSemaphoreCreateMutex();
    mutex_nvs   = xSemaphoreCreateMutex();
    mutex_rtc   = xSemaphoreCreateMutex();
    mutex_fs    = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK((mutex_dados && mutex_nvs && mutex_rtc && mutex_fs) ? ESP_OK : ESP_ERR_NO_MEM);

    ds3231_init();
    littlefs_init();
    carregar_historico();
    carregar_negados();

    // Filas: pedidos e respostas sao transmitidos por copia.
    fila_rfid           = xQueueCreate(8, sizeof(leitura_rfid_t));
    fila_botoes         = xQueueCreate(8, sizeof(evento_botao_t));
    fila_leds           = xQueueCreate(1, sizeof(comando_led_t));
    fila_cadastro       = xQueueCreate(8, sizeof(comando_cartao_t));
    fila_remocao        = xQueueCreate(8, sizeof(comando_cartao_t));
    fila_consulta       = xQueueCreate(8, sizeof(comando_cartao_t));
    fila_respostas_porta = xQueueCreate(24, sizeof(resposta_cartao_t));
    ESP_ERROR_CHECK((fila_rfid && fila_botoes && fila_leds && fila_cadastro &&
                     fila_remocao && fila_consulta && fila_respostas_porta) ? ESP_OK : ESP_ERR_NO_MEM);

    // CORE 0 - gerenciamento dos cartoes; Wi-Fi e HTTP tambem no Core 0.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_cadastrar, "Cadastro", 4096, NULL, 4, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_remover,   "Remocao",  4096, NULL, 5, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_consultar, "Consulta", 4096, NULL, 6, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // CORE 1 - controle fisico. Criar o consumidor antes dos produtores.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_leds,   "LEDs",   4096, NULL, 6, &handle_leds, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_porta,  "Porta",  4096, NULL, 7, NULL, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_botoes, "Botoes", 4096, NULL, 5, NULL, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_rfid,   "RFID",   4096, NULL, 5, NULL, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    wifi_init();
    servidor_http_init();
    ESP_LOGI(TAG, "Sistema pronto. Aproxime um cartao");
    // app_main termina; as sete tasks continuam sob o FreeRTOS.
}
