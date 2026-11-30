/*
 * Monitoreo ambiental con ESP32
 *  - Lee temperatura y presion con un BMP280 (I2C) cada 3 segundos
 *  - Guarda cada muestra en la MicroSD (SPI) en un archivo CSV
 *  - Si una lectura falla no se reinicia: la descarta, cuenta el error y reintenta
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/spi_common.h"
#include "i2cdev.h"
#include "bmp280.h"

/* ---------- Pines ---------- */
#define SDA_PIN   GPIO_NUM_21   // Sensor BMP280 (I2C)
#define SCL_PIN   GPIO_NUM_22
#define PIN_MISO  19            // Modulo MicroSD (SPI)
#define PIN_MOSI  23
#define PIN_CLK   18
#define PIN_CS    5

/* ---------- Ajustes ---------- */
#define PUNTO_MONTAJE  "/sdcard"
#define ARCHIVO        PUNTO_MONTAJE "/datos.csv"   // nombre corto (8.3)
#define INTERVALO_MS   3000

static const char *TAG = "MONITOR";
static bmp280_t dev;            // el sensor
static sdmmc_card_t *card;      // la tarjeta

/* ------------------------------------------------------------------ */
/* SD: monta la tarjeta. Devuelve true si quedo lista para escribir.   */
/* ------------------------------------------------------------------ */
static bool montar_sd(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,    // nunca formatear sola
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_PROBING;  // 400 kHz: lento pero muy estable

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    esp_err_t ret = spi_bus_initialize(host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el bus SPI (%s)", esp_err_to_name(ret));
        return false;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = PIN_CS;
    slot_config.host_id = host.slot;

    ret = esp_vfs_fat_sdspi_mount(PUNTO_MONTAJE, &host, &slot_config,
                                  &mount_config, &card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo montar la SD (%s)", esp_err_to_name(ret));
        spi_bus_free(host.slot);   // libera el bus para poder reintentar
        return false;
    }

    ESP_LOGI(TAG, "SD lista");
    sdmmc_card_print_info(stdout, card);
    return true;
}

/* Desmonta la SD y libera el bus, para poder volver a montarla. */
static void desmontar_sd(void)
{
    esp_vfs_fat_sdcard_unmount(PUNTO_MONTAJE, card);
    spi_bus_free(SDSPI_DEFAULT_HOST);
}

/* ------------------------------------------------------------------ */
/* Sensor: prepara el BMP280. Devuelve true si responde.               */
/* ------------------------------------------------------------------ */
static bool iniciar_sensor(void)
{
    memset(&dev, 0, sizeof(dev));

    bmp280_params_t params;
    bmp280_init_default_params(&params);

    if (bmp280_init_desc(&dev, BMP280_I2C_ADDRESS_0, I2C_NUM_0,
                         SDA_PIN, SCL_PIN) != ESP_OK) {
        return false;
    }
    if (bmp280_init(&dev, &params) != ESP_OK) {
        bmp280_free_desc(&dev);
        return false;
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Filtro: rechaza datos imposibles o saltos bruscos entre lecturas.   */
/* ------------------------------------------------------------------ */
static bool lectura_valida(float temp, float pres, bool hay_previa,
                           float temp_prev, float pres_prev)
{
    // Rango real de operacion del BMP280
    if (temp < -40.0f || temp > 85.0f)     return false;
    if (pres < 300.0f || pres > 1100.0f)   return false;

    // Un salto grande en solo 3 s no es fisicamente posible
    if (hay_previa) {
        if (fabsf(temp - temp_prev) > 5.0f)    return false;
        if (fabsf(pres - pres_prev) > 10.0f)   return false;
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Guarda una muestra: abre, escribe una linea y cierra de inmediato,  */
/* asi si se va la luz no se pierde lo ya grabado.                     */
/* ------------------------------------------------------------------ */
static bool guardar_muestra(long long segundos, float temp, float pres)
{
    struct stat st;
    bool archivo_nuevo = (stat(ARCHIVO, &st) != 0);

    FILE *f = fopen(ARCHIVO, "a");
    if (f == NULL) {
        return false;
    }
    if (archivo_nuevo) {
        fprintf(f, "segundos,temperatura_C,presion_hPa\n");
    }
    fprintf(f, "%lld,%.2f,%.2f\n", segundos, temp, pres);
    fclose(f);
    return true;
}

/* ------------------------------------------------------------------ */
void app_main(void)
{
    ESP_ERROR_CHECK(i2cdev_init());

    bool sensor_ok = iniciar_sensor();
    bool sd_ok = montar_sd();

    // Contadores para saber como fue la corrida
    int muestras = 0;            // lecturas buenas
    int guardadas = 0;           // escritas en la SD
    int errores_lectura = 0;     // el sensor no respondio
    int descartadas = 0;         // datos imposibles
    int errores_sd = 0;          // fallos al escribir

    int fallos_seguidos = 0;     // lecturas fallidas una tras otra
    int descartes_seguidos = 0;
    int errores_sd_seguidos = 0;

    bool hay_previa = false;
    float temp_prev = 0.0f, pres_prev = 0.0f;

    while (1) {
        long long seg = esp_timer_get_time() / 1000000;   // segundos desde el arranque

        /* --- Si el sensor no esta listo, intenta de nuevo --- */
        if (!sensor_ok) {
            sensor_ok = iniciar_sensor();
            if (!sensor_ok) {
                ESP_LOGW(TAG, "El sensor no responde, reintentando...");
                vTaskDelay(pdMS_TO_TICKS(INTERVALO_MS));
                continue;
            }
        }

        /* --- Lee el sensor --- */
        float temp, pres_pa, hum;
        esp_err_t err = bmp280_read_float(&dev, &temp, &pres_pa, &hum);

        if (err != ESP_OK) {
            errores_lectura++;
            fallos_seguidos++;
            ESP_LOGW(TAG, "Lectura fallida (total %d)", errores_lectura);

            if (fallos_seguidos >= 3) {
                ESP_LOGW(TAG, "3 fallos seguidos: reiniciando el sensor");
                bmp280_free_desc(&dev);
                sensor_ok = iniciar_sensor();
                fallos_seguidos = 0;
                hay_previa = false;
            }
            vTaskDelay(pdMS_TO_TICKS(INTERVALO_MS));
            continue;
        }
        fallos_seguidos = 0;

        float pres = pres_pa / 100.0f;   // Pa -> hPa

        /* --- Descarta datos imposibles --- */
        if (!lectura_valida(temp, pres, hay_previa, temp_prev, pres_prev)) {
            descartadas++;
            descartes_seguidos++;
            ESP_LOGW(TAG, "Lectura descartada: T=%.2f P=%.2f (total %d)",
                     temp, pres, descartadas);

            // Si 3 seguidas parecen "raras", quiza el cambio es real:
            // toma la siguiente como nueva referencia.
            if (descartes_seguidos >= 3) {
                hay_previa = false;
                descartes_seguidos = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(INTERVALO_MS));
            continue;
        }
        descartes_seguidos = 0;
        temp_prev = temp;
        pres_prev = pres;
        hay_previa = true;
        muestras++;

        ESP_LOGI(TAG, "T: %.2f C | P: %.2f hPa", temp, pres);

        /* --- Guarda en la SD --- */
        if (sd_ok) {
            if (guardar_muestra(seg, temp, pres)) {
                guardadas++;
                errores_sd_seguidos = 0;
            } else {
                errores_sd++;
                errores_sd_seguidos++;
                ESP_LOGW(TAG, "No se pudo escribir en la SD (total %d)", errores_sd);

                if (errores_sd_seguidos >= 5) {
                    ESP_LOGW(TAG, "SD con fallos seguidos: se desmonta y se reintenta luego");
                    desmontar_sd();
                    sd_ok = false;
                    errores_sd_seguidos = 0;
                }
            }
        } else if (muestras % 10 == 0) {
            // Sin SD: cada 10 muestras intenta montarla otra vez
            sd_ok = montar_sd();
        }

        /* --- Resumen cada 20 muestras --- */
        if (muestras % 20 == 0) {
            ESP_LOGI(TAG, "RESUMEN: buenas=%d guardadas=%d err_lectura=%d "
                          "descartadas=%d err_sd=%d",
                     muestras, guardadas, errores_lectura, descartadas, errores_sd);
        }

        vTaskDelay(pdMS_TO_TICKS(INTERVALO_MS));
    }
}
