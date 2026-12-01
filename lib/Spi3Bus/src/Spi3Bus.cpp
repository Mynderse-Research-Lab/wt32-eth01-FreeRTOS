#include "Spi3Bus.h"
#include "Class1Gate.h"

#include "gantry_app_constants.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace spi3 {
namespace {

const char* TAG = "Spi3Bus";
SemaphoreHandle_t g_mutex = nullptr;
bool g_ready = false;

// Total budget for Class 1 to go idle before an SPI3 access gives up.
constexpr uint32_t kClass1WaitMs = 8;
// Re-checks if Class 1 re-entered between our wake-up and taking the mutex.
constexpr int kClass1RetryAttempts = 4;
constexpr uint32_t kMutexTimeoutMs = 50;

esp_err_t withLocked(const std::function<esp_err_t()>& fn) {
    if (!g_ready || g_mutex == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const TickType_t start = xTaskGetTickCount();
    const TickType_t budget = pdMS_TO_TICKS(kClass1WaitMs);
    for (int attempt = 0; attempt < kClass1RetryAttempts; ++attempt) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        const TickType_t remaining = (elapsed < budget) ? (budget - elapsed) : 0;
        if (!class1gate::waitIdleTicks(remaining)) {
            break;
        }
        if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(kMutexTimeoutMs)) != pdTRUE) {
            ESP_LOGE(TAG, "SPI3 mutex timeout");
            return ESP_ERR_TIMEOUT;
        }
        if (!class1gate::active()) {
            const esp_err_t err = fn();
            xSemaphoreGive(g_mutex);
            return err;
        }
        // Class 1 started again between the wake-up and the mutex: back off.
        xSemaphoreGive(g_mutex);
    }
    ESP_LOGW(TAG, "SPI3 deferred: Class 1 critical timeout");
    return ESP_ERR_TIMEOUT;
}

}  // namespace

bool init() {
    if (g_ready) {
        return true;
    }

    g_mutex = xSemaphoreCreateMutex();
    if (g_mutex == nullptr) {
        ESP_LOGE(TAG, "mutex create failed");
        return false;
    }
    class1gate::init();

    gpio_config_t cs_cfg = {};
    cs_cfg.pin_bit_mask = (1ULL << SPI3_CS_MCP_GPIO);
    cs_cfg.mode = GPIO_MODE_OUTPUT;
    cs_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cs_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cs_cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&cs_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "CS_MCP gpio_config failed");
        vSemaphoreDelete(g_mutex);
        g_mutex = nullptr;
        return false;
    }
    gpio_set_level(static_cast<gpio_num_t>(SPI3_CS_MCP_GPIO), 1);

    spi_bus_config_t bus_cfg = {};
    bus_cfg.miso_io_num = SPI3_MISO_GPIO;
    bus_cfg.mosi_io_num = SPI3_MOSI_GPIO;
    bus_cfg.sclk_io_num = SPI3_SCLK_GPIO;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 4096;

    esp_err_t err = spi_bus_initialize(SPI3_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        vSemaphoreDelete(g_mutex);
        g_mutex = nullptr;
        return false;
    }

    g_ready = true;
    ESP_LOGI(TAG,
             "SPI3 ready (SCLK=%d MOSI=%d MISO=%d CS_MCP=%d); TFT CS=%d; "
             "Class1 deferral enabled",
             SPI3_SCLK_GPIO, SPI3_MOSI_GPIO, SPI3_MISO_GPIO, SPI3_CS_MCP_GPIO, SPI3_CS_TFT_GPIO);
    return true;
}

bool isReady() { return g_ready; }

spi_host_device_t host() { return SPI3_HOST; }

esp_err_t withMcp(const std::function<esp_err_t()>& fn) { return withLocked(fn); }

esp_err_t withTft(const std::function<esp_err_t()>& fn) { return withLocked(fn); }

}  // namespace spi3
