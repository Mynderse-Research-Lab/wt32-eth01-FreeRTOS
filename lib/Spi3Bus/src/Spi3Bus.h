#ifndef SPI3_BUS_H
#define SPI3_BUS_H

#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <functional>

/**
 * @file Spi3Bus.h
 * @brief Shared SPI3 for MCP23S17 (ESP CS) + TFT (MCP software CS).
 *
 * Class 1 (SPI2 / EIP scanner) has priority: SPI3 waits while Class1Gate is
 * active.
 */

namespace spi3 {

bool init();
bool isReady();

spi_host_device_t host();

esp_err_t withMcp(const std::function<esp_err_t()>& fn);
esp_err_t withTft(const std::function<esp_err_t()>& fn);

}  // namespace spi3

#endif  // SPI3_BUS_H
