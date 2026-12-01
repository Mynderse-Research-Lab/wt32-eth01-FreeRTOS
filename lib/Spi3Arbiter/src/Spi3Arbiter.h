#ifndef SPI3_ARBITER_H
#define SPI3_ARBITER_H

#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <functional>

/**
 * @file Spi3Arbiter.h
 * @brief Decides whose turn it is on SPI3, which the MCP23S17 and the TFT share.
 *
 * Class 1 (SPI2 / EIP scanner) has priority: SPI3 waits while Class1Gate is
 * active.
 */

namespace spi3 {

bool init();
bool isReady();

spi_host_device_t host();

/// Run fn with SPI3 to itself, once Class1Gate is idle. ESP_ERR_TIMEOUT if
/// Class 1 stays active or the bus is held too long; ESP_ERR_INVALID_STATE
/// before init.
esp_err_t withBus(const std::function<esp_err_t()>& fn);

}  // namespace spi3

#endif  // SPI3_ARBITER_H
