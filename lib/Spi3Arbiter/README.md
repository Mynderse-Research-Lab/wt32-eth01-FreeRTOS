# Spi3Arbiter

*[README](/README.md) › [Knowledge transfer](/docs/KNOWLEDGE_TRANSFER.md) ›
[Gantry firmware](/GANTRY_FIRMWARE.md) › [Libraries](/lib/README.md) ›
Spi3Arbiter*

**Read this when** you need to know what Spi3Arbiter does, where it sits and who
uses it.

Owns SPI3. The MCP23S17 (chip select GPIO2) and the ST7789 (chip select GPIO32)
share this bus. The W5500 is on SPI2 and does not use this component.

## Maturity

Runs on the gantry. G-D3 and G-D6 are open and concern this bus.

**Contact:** the Gantry team, Mynderse Research Lab.

## Dependencies

`Class1Gate`, and ESP-IDF `esp_driver_spi`, `esp_driver_gpio`, `log` and
`freertos`. Pin numbers and clock rates come from
`include/gantry_app_constants.h`.

## Consumers

`bootInitIo` calls `spi3::init`. `SpiDisplay` takes `withBus` for each TFT
write. The MCP23S17 driver uses the bus with Class1Gate as its guard and does
not take the window (G-D3). The Class 1 flag that SPI3 users wait on is in
Class1Gate.

## Build and test

Registered from `idf/CMakeLists.txt`. Not host-tested; the Class 1 counter's
test is `test_class1_gate` in Class1Gate.

## Open items

G-D3, G-D6.

## See also

-   **Down:** [Spi3Arbiter reference](REFERENCE.md), the facts: API, timing,
    keys, errors.
-   **Up:** [Libraries](/lib/README.md).
