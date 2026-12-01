#ifndef SPI_DISPLAY_H
#define SPI_DISPLAY_H

#include "MCP23S17.h"

#include <cstdint>

/**
 * @file SpiDisplay.h
 * @brief Settings for the ST7789 TFT on the shared SPI3.
 *
 * The driver sets the TFT chip select itself on an ESP GPIO (the SPI device
 * has spics_io_num = -1). DC and reset are MCP23S17 pins; the backlight is
 * PWM on an ESP GPIO.
 */

namespace display {

struct SpiDisplayConfig {
    mcp23s17_handle_t mcp = nullptr;
    int mcp_cs_pin = -1;
    int esp_cs_pin = -1;  // Direct ESP GPIO CS (e.g. GPIO2 shared with MCP or unique GPIO)
    int mcp_dc_pin = -1;
    int mcp_res_pin = -1;
    int mcp_blk_pin = -1; // Unused if esp_blk_pin is set
    int esp_blk_pin = -1; // Native ESP GPIO for backlight PWM
    uint32_t clock_hz = 20000000;
};

}  // namespace display

#endif  // SPI_DISPLAY_H
