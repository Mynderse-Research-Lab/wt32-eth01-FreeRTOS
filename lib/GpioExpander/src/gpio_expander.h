/**
 * @file gpio_expander.h
 * @brief GPIO Expander Abstraction Layer for MCP23S17
 */

#ifndef GPIO_EXPANDER_H
#define GPIO_EXPANDER_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mcp23s17_config_t mcp23s17_config_t;
typedef struct mcp23s17_handle* mcp23s17_handle_t;

#define GPIO_DIRECT_PIN_BASE        0x10
#define GPIO_EXPANDER_DIRECT_FLAG   0x100
#define GPIO_EXPANDER_DIRECT_MASK   0x0FF
#define GPIO_EXPANDER_DIRECT_PIN(gpio_num) \
  (GPIO_EXPANDER_DIRECT_FLAG | ((int)(gpio_num) & GPIO_EXPANDER_DIRECT_MASK))

bool gpio_expander_init(const mcp23s17_config_t* mcp_config);
void gpio_expander_deinit(void);
esp_err_t gpio_expander_set_direction(int pin, bool is_output);
esp_err_t gpio_expander_set_pullup(int pin, bool enable);
esp_err_t gpio_expander_write(int pin, uint8_t level);
uint8_t gpio_expander_read(int pin);
mcp23s17_handle_t gpio_expander_get_mcp_handle(void);
uint8_t gpio_expander_read_port_b(void);
/** True once gpio_expander_init has a chip handle. */
bool gpio_expander_ready(void);
/** TFT data/command line (MCP_TFT_DC): 0 command, 1 data. */
esp_err_t gpio_expander_tft_dc_set(uint8_t level);
/** TFT reset line (MCP_TFT_RES): 0 holds the panel in reset. */
esp_err_t gpio_expander_tft_res_set(uint8_t level);
/** Output latch bit of an MCP pin (what the chip holds as written). */
esp_err_t gpio_expander_read_latch(int pin, uint8_t* level);
/** MCP23S17 config read-back; ESP_ERR_INVALID_RESPONSE when it no longer matches. */
esp_err_t gpio_expander_verify(uint8_t* iocon, uint8_t* iodira, uint8_t* iodirb);

esp_err_t gpio_expander_configure_field_and_ui(void);
esp_err_t field_dout_set(unsigned channel, bool level);
bool field_din_get(unsigned channel);

/** W5500 RSTn via MCP PB7 — for W5500Config.rst_set_level */
void gpio_expander_w5500_rst_set_level(void* ctx, int level);

#ifdef __cplusplus
}
#endif

#endif // GPIO_EXPANDER_H
