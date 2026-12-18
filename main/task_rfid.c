#include "sistema.h"
#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_rom_sys.h"

// Registradores MFRC522
#define COMMAND_REG      0x01
#define COM_IRQ_REG      0x04
#define ERROR_REG        0x06
#define FIFO_DATA_REG    0x09
#define FIFO_LEVEL_REG   0x0A
#define CONTROL_REG      0x0C
#define BIT_FRAMING_REG  0x0D
#define MODE_REG         0x11
#define TX_CONTROL_REG   0x14
#define TX_ASK_REG       0x15
#define T_MODE_REG       0x2A
#define T_PRESCALER_REG  0x2B
#define T_RELOAD_H_REG   0x2C
#define T_RELOAD_L_REG   0x2D
#define VERSION_REG      0x37

#define PCD_IDLE         0x00
#define PCD_TRANSCEIVE   0x0C
#define PCD_RESET        0x0F

static const char *TAG = "RFID";
static spi_device_handle_t spi;

// Escrever registrador
static void rfid_write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {
        (uint8_t)((reg << 1) & 0x7E),
        value
    };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx
    };

    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));
}

// Ler registrador
static uint8_t rfid_read(uint8_t reg)
{
    uint8_t tx[2] = {
        (uint8_t)(0x80 | ((reg << 1) & 0x7E)),
        0
    };
    uint8_t rx[2] = {0};

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
        .rx_buffer = rx
    };

    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));

    return rx[1];
}

static void rfid_set_bits(uint8_t reg, uint8_t mask)
{
    rfid_write(reg, rfid_read(reg) | mask);
}

static void rfid_clear_bits(uint8_t reg, uint8_t mask)
{
    rfid_write(reg, rfid_read(reg) & ~mask);
}

// Inicializar SPI e RC522
void rfid_init(void)
{
    gpio_config_t rst_config = {
        .pin_bit_mask = 1ULL << RFID_RST,
        .mode = GPIO_MODE_OUTPUT
    };

    ESP_ERROR_CHECK(gpio_config(&rst_config));

    gpio_set_level(RFID_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    gpio_set_level(RFID_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    spi_bus_config_t bus = {
        .mosi_io_num = RFID_MOSI,
        .miso_io_num = RFID_MISO,
        .sclk_io_num = RFID_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1
    };

    ESP_ERROR_CHECK(spi_bus_initialize(
        SPI2_HOST, &bus, SPI_DMA_DISABLED
    ));

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 1000000,
        .mode = 0,
        .spics_io_num = RFID_SS,
        .queue_size = 1
    };

    ESP_ERROR_CHECK(spi_bus_add_device(
        SPI2_HOST, &dev, &spi
    ));

    rfid_write(COMMAND_REG, PCD_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));

    rfid_write(T_MODE_REG, 0x8D);
    rfid_write(T_PRESCALER_REG, 0x3E);
    rfid_write(T_RELOAD_H_REG, 0);
    rfid_write(T_RELOAD_L_REG, 30);
    rfid_write(TX_ASK_REG, 0x40);
    rfid_write(MODE_REG, 0x3D);

    rfid_set_bits(TX_CONTROL_REG, 0x03);
}

// Enviar comando ao cartão
static bool rfid_transceive(
    const uint8_t *tx, uint8_t tx_len,
    uint8_t last_bits,
    uint8_t *rx, uint8_t *rx_len,
    uint8_t *rx_bits)
{
    rfid_write(COMMAND_REG, PCD_IDLE);
    rfid_write(COM_IRQ_REG, 0x7F);
    rfid_write(FIFO_LEVEL_REG, 0x80);

    for (int i = 0; i < tx_len; i++) {
        rfid_write(FIFO_DATA_REG, tx[i]);
    }

    rfid_write(BIT_FRAMING_REG, last_bits & 7);
    rfid_write(COMMAND_REG, PCD_TRANSCEIVE);
    rfid_set_bits(BIT_FRAMING_REG, 0x80);

    bool finished = false;

    for (int i = 0; i < 1000; i++) {
        uint8_t irq = rfid_read(COM_IRQ_REG);

        if (irq & 0x30) {
            finished = true;
            break;
        }

        if (irq & 0x01) break;

        esp_rom_delay_us(100);
    }

    rfid_clear_bits(BIT_FRAMING_REG, 0x80);

    if (!finished) return false;

    if (rfid_read(ERROR_REG) & 0x13) {
        return false;
    }

    uint8_t count = rfid_read(FIFO_LEVEL_REG);

    if (count == 0 || count > *rx_len) {
        return false;
    }

    for (int i = 0; i < count; i++) {
        rx[i] = rfid_read(FIFO_DATA_REG);
    }

    *rx_len = count;
    *rx_bits = rfid_read(CONTROL_REG) & 0x07;

    return true;
}

// Leitura continua, anticolisao e rearmamento por ausencia do cartao.
void task_rfid(void *pvParameters)
{
    (void)pvParameters;
    uint8_t version = rfid_read(VERSION_REG);
    ESP_LOGI(TAG, "Versao RC522: 0x%02X", version);
    bool rfid_ok = version != 0 && version != 0xFF;
    if (!rfid_ok)
        ESP_LOGE(TAG, "Falha no RFID; interface web permanece disponivel");
    uint8_t uid[4], uid_anterior[4] = {0};
    bool cartao_presente = false;
    uint32_t revisao_vista = revisao_cartoes();
    TickType_t ultimo_sucesso = xTaskGetTickCount();
    TickType_t ciclo = xTaskGetTickCount();
    while (1) {
        uint32_t revisao_atual = revisao_cartoes();
        if (revisao_atual != revisao_vista) {
            cartao_presente = false;
            revisao_vista = revisao_atual;
        }

        bool leitura_ok = false;
        if (rfid_ok) {
            do {
                uint8_t buffer[16];
                uint8_t len = sizeof(buffer);
                uint8_t bits = 0;

                // Procurar cartão (REQA)
                uint8_t request[] = {0x26};

                if (!rfid_transceive(
                    request, 1, 7, buffer, &len, &bits)) {
                    break;
                }

                if (len != 2 || bits != 0) break;

                // Anticolisão nível 1
                uint8_t anticoll[] = {0x93, 0x20};

                len = sizeof(buffer);

                if (!rfid_transceive(
                    anticoll, 2, 0, buffer, &len, &bits)) {
                    break;
                }

                if (len != 5 || bits != 0) break;

                uint8_t bcc = buffer[0] ^ buffer[1] ^
                              buffer[2] ^ buffer[3];

                if (bcc != buffer[4]) break;

                // 0x88 indica UID com mais de 4 bytes
                if (buffer[0] == 0x88) break;

                memcpy(uid, buffer, 4);
                leitura_ok = true;
            } while (0);
        }
        if (leitura_ok) {
            ultimo_sucesso = xTaskGetTickCount();
            if (!cartao_presente || memcmp(uid, uid_anterior, 4) != 0) {
                leitura_rfid_t leitura;
                memcpy(leitura.uid, uid, 4);
                // Se a fila estiver cheia, tenta novamente no proximo ciclo.
                if (xQueueSend(fila_rfid, &leitura, 0) == pdTRUE) {
                    memcpy(uid_anterior, uid, 4);
                    cartao_presente = true;
                }
            }
        } else if (xTaskGetTickCount() - ultimo_sucesso >= pdMS_TO_TICKS(500)) {
            cartao_presente = false;
        }
        // Se uma transacao demorar mais que o periodo, evita leituras acumuladas.
        if (xTaskGetTickCount() - ciclo >= pdMS_TO_TICKS(70))
            ciclo = xTaskGetTickCount();
        vTaskDelayUntil(&ciclo, pdMS_TO_TICKS(70));
    }
}
