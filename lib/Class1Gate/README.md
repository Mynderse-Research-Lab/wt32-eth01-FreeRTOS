# Class1Gate

*[README](/README.md) › [Knowledge transfer](/docs/KNOWLEDGE_TRANSFER.md) ›
[Gantry firmware](/GANTRY_FIRMWARE.md) › [Libraries](/lib/README.md) ›
Class1Gate*

**Read this when** you need to know what Class1Gate does, where it sits and who
uses it.

The Class 1 exchange flag. The EtherNet/IP scanner enters the gate before each
Class 1 exchange on SPI2 and leaves it afterwards. Class 1 has priority: SPI3
work waits until the gate is idle.

## Maturity

Runs on the gantry. The code moved out of Spi3Bus unchanged (X-12).

**Contact:** the Gantry team, Mynderse Research Lab.

## Dependencies

ESP-IDF `freertos` only.

## Consumers

-   The EtherNet/IP scanner enters and leaves around each exchange
    (`EipScannerTask.cpp`, `EipScannerConfig.cpp`).
-   Spi3Arbiter waits on it before taking the bus; `spi3::init` calls
    `class1gate::init`.
-   Boot hands `class1_gate_wait_idle` and `class1_gate_active` to the MCP23S17
    driver as its bus guard (`src/main/main_init_io.cpp`).
-   The TFT UI task skips a cycle while it is active
    (`src/main/main_tasks.cpp`).

## Build and test

Registered from `idf/CMakeLists.txt`. Host test: `test_class1_gate` (the nesting
counter). The event-group wait is not host-tested.

## Open items

X-12, G-D3.

## See also

-   **Down:** [Class1Gate reference](REFERENCE.md), the facts: API, timing,
    errors.
-   **Up:** [Libraries](/lib/README.md).
