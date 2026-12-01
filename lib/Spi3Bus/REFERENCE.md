# Spi3Bus reference

*[README](/README.md) › [Knowledge transfer](/docs/KNOWLEDGE_TRANSFER.md) ›
[Gantry firmware](/GANTRY_FIRMWARE.md) › [Libraries](/lib/README.md) ›
[Spi3Bus](README.md) › Reference*

**Read this when** you need an exact fact: a signature, a unit, a timeout, a key
or a return value.

Public header: `lib/Spi3Bus/src/Spi3Bus.h`. The Class 1 flag is in
[Class1Gate](/lib/Class1Gate/REFERENCE.md).

## API

```c
bool init();
bool isReady();
spi_host_device_t host();

esp_err_t withMcp(const std::function<esp_err_t()>& fn);
esp_err_t withTft(const std::function<esp_err_t()>& fn);
```

`init` is idempotent: a second call returns true. `withMcp` and `withTft` return
`ESP_ERR_INVALID_STATE` when the bus is not ready. They return `ESP_ERR_TIMEOUT`
when the Class 1 wait or the mutex wait fails (`Spi3Bus.cpp:32–48`). Otherwise
they return the callback's `esp_err_t`.

## Locks

Three locks can sit on one SPI3 transfer:

1.  The Class 1 gate (Class1Gate). `withMcp` and `withTft` wait until it is idle
    before taking the bus mutex. A transfer that has already started is not
    aborted. G-D3.
2.  The Spi3Bus mutex. `withMcp` and `withTft` take it.
3.  The MCP23S17 mutex. The MCP driver takes it on its own. `withMcp` does not.
    G-D6.

A TFT data/command change takes the Spi3Bus mutex and then the MCP mutex. This
tree does not take them in the other order. The ESP-IDF SPI device lock inside
`spi_device_polling_transmit` is a fourth wait, and these timeouts do not bound
it.

## Timing

From `Spi3Bus.cpp:18–21`:

| Constant | Value |
|---|---|
| `kClass1WaitMs` | 8 ms, shared by up to `kClass1RetryAttempts` (4) tries |
| `kMutexTimeoutMs` | 50 ms |

Clocks, from `include/gantry_app_constants.h:45–46`: MCP 1 MHz
(`SPI3_MCP_CLOCK_HZ`), TFT 20 MHz (`SPI3_TFT_CLOCK_HZ`).

## AppConfig

None. Pins and clocks are compile-time.

## Errors

`init` returns false if the mutex cannot be created or the SPI bus install
fails. `withMcp` and `withTft` return the codes above. The component starts no
task.

## Console

None.

## Usage

```c
spi3::init();
spi3::withTft([]() -> esp_err_t {
    // one TFT transfer
    return ESP_OK;
});
```

## Known issues

Found in the library review of 2026-11-26 (at `1caa98c`) and not tracked as open
items. Not re-checked since; confirm against the code before acting.

| # | Category | Location | Finding | Evidence |
|---|---|---|---|---|
| S3 | risk | `Spi3Bus.h` (`std::function` parameters) | Lambdas capturing three words probably exceed the `std::function` small-buffer size on Xtensa, so every TFT data write may allocate on core 0 | Suggested: check `sizeof(std::_Any_data)` on target, or trace the heap |
| S4 | cleanup | `Spi3Bus.cpp:36, 47`; `CMakeLists.txt:6`, `Spi3Bus.cpp:4` | Failure logs are not rate-limited; the library includes an app header for pin numbers | Confirmed |

## Documents

Pin names are the block at `include/gantry_app_constants.h:40–71`. Open items:
G-D3, G-D6 in `docs/OPEN_ITEMS.md`.

## See also

-   **Up:** [Spi3Bus README](README.md), [Libraries](/lib/README.md).
