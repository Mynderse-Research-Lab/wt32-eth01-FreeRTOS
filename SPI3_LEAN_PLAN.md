# SPI3 lean-up plan

**Read this when** you work on SPI3, the MCP23S17, the TFT or the Class 1 wait,
or review branch `refac/spi3-lean`.

The working plan for open item X-12. Once the branch is merged, it shrinks to a
short record of the decisions or is deleted.

## Why

SPI3 carries two devices: the MCP23S17 expander, with a hardware chip select,
and the ST7789 TFT, whose chip select (GPIO 32) the driver sets by hand.
ESP-IDF's SPI master driver already shares one bus between devices: it queues
the transfers of different devices, and `spi_device_acquire_bus` holds the bus
for a sequence (`components/esp_driver_spi/include/driver/spi_master.h`, ESP-IDF
v6.0). The code adds its own layers on top, and they overlap. Line numbers in
this section are at `759a93f`, before stage 1:

-   **Bus setup in two places.** `spi3::init()` sets up SPI3 and the MCP23S17
    chip-select pin ([Spi3Bus.cpp:116](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/lib/Spi3Bus/src/Spi3Bus.cpp#L116)); the
    MCP23S17 driver can set up the bus too
    ([MCP23S17.cpp:42](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/lib/MCP23S17/src/MCP23S17.cpp#L42)), switched off here
    with `skip_bus_init`.
-   **The Class 1 wait in three places.** Spi3Bus's `withLocked`
    ([Spi3Bus.cpp:67](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/lib/Spi3Bus/src/Spi3Bus.cpp#L67)), the MCP23S17 lock
    ([MCP23S17Bus.cpp:53](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/lib/MCP23S17/src/MCP23S17Bus.cpp#L53)), which makes a
    generic chip driver depend on Spi3Bus, and the TFT UI task
    ([main_tasks.cpp:66](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/src/main/main_tasks.cpp#L66)).
-   **The Class 1 flag lives in Spi3Bus,** so EtherNetIP depends on an SPI3
    library
    ([EipScannerTask.cpp:173](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/lib/EtherNetIP/src/task/EipScannerTask.cpp#L173)).
-   **The display reaches past the pin map.** SpiDisplay sets the TFT's DC (PB5)
    and reset (PB6) with the raw MCP23S17 handle from
    `gpio_expander_get_mcp_handle`; every other expander pin goes through
    GpioExpander.
-   **Dead code.** The `SpiDisplay` class (`lib/SpiDisplay/src/SpiDisplay.cpp`,
    deleted in stage 1) registers a second TFT device and is never called; boot
    uses `UiManager` and `St7789Driver`
    ([main_init_io.cpp:138](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/src/main/main_init_io.cpp#L138)). The
    expander-driven chip select and backlight branches are off (`mcp_cs_pin` and
    `mcp_blk_pin` are -1 at
    [main_init_io.cpp:119](https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS/blob/759a93f/src/main/main_init_io.cpp#L119)), and that line's
    comment names GPIO2 for a chip select on GPIO 32. `spi3::mutex()` and
    `spi3::deinit()` have no callers.

The MCP23S17 driver's own mutex stays: `spi_device_polling_transmit` is not
thread safe when several tasks use one device (`spi_master.h`), and the mutex
also guards the cached output registers.

## Target layering

```text
EtherNetIP ─────────────> Class1Gate <── Spi3Arbiter <── St7789Driver (SpiDisplay)
                                              ^
                               bus guard, wired at boot
                                              |
GpioExpander ──> MCP23S17 ────────────────────┘
SpiDisplay ────> GpioExpander (TFT DC and reset)
```

-   **`Class1Gate`**: the Class 1 flag and its wait (`enter`, `exit`, `active`,
    `waitIdle`). Depends only on FreeRTOS.
-   **`Spi3Arbiter`** (today's Spi3Bus): sets up SPI3 once, waits for Class 1 in
    one place, and gives a time-limited exclusive window for sequences ESP-IDF
    cannot keep together, such as the TFT's DC write plus pixels.
-   **`MCP23S17`**: a chip driver only. Registers, cached outputs, its
    per-device mutex, and a bus guard handed in at init. No `spi3_*` calls and
    no bus setup.
-   **`GpioExpander`**: this board's pin map, including the TFT's DC and reset.
-   **`SpiDisplay`**: takes the arbiter's window for each TFT write and sets DC
    through GpioExpander inside it, as today. Setting DC before the window opens
    is part of G-D3.

## Stage 1: dead code

One commit each. No change to Class 1 code.

**Status:** steps 1 to 3 done (`a70445d`, `e0eeb3c`, `63c5ab2`). Step 4 waits
for the PB4 decision, and the boot check on the cell is still open.

1.  Delete the `SpiDisplay` class; `SpiDisplay.h` keeps only `SpiDisplayConfig`.
    Update the "optional TFT stub" line in
    [GANTRY_FIRMWARE.md](GANTRY_FIRMWARE.md) and the SpiDisplay docs.
2.  Remove the `mcp_cs_pin` and `mcp_blk_pin` options and their branches in
    `St7789Driver` and `UiManager`; fix the GPIO2 comment.
3.  Remove `spi3::mutex()` and `spi3::deinit()`.
4.  PB4 (`MCP_TFT_BLK`), if decided: stop configuring it as an output
    ([gpio_expander.c:142](/lib/GpioExpander/src/gpio_expander.c#L142)) and drop
    it from the console's I/O report
    ([gantry_console_io.cpp:225](/src/console/system/gantry_console_io.cpp#L225)).

**Gate:** host tests pass with unchanged case counts, `idf.py build` shows no
new warnings, and one boot on the cell shows the TFT dashboard, the knob and the
gripper working.

## Stage 2: one owner per job

Stage 2 moves each job to one owner without changing behavior. The MCP23S17
still waits only for Class 1, not for the TFT's window, and the TFT task keeps
its own Class 1 skip. Changing either is G-D3's decision, made afterwards in one
place: today an expander access from another task can land between two pixel
batches while the TFT's chip select is low
([St7789Driver.cpp:254](/lib/SpiDisplay/src/driver/St7789Driver.cpp#L254)). One
commit each, in this order.

**Status:** steps 5 to 9 done; the gate is open.

5.  Add `Class1Gate`; the scanner and Spi3Bus use it.
6.  Hand MCP23S17 its bus guard at init (boot wires Class1Gate's wait, as the
    driver used before); remove its Class 1 calls, its bus setup and
    `skip_bus_init`.
7.  Rename Spi3Bus to `Spi3Arbiter`; give it the one Class 1 wait and the
    exclusive window; the TFT writes use the window. The TFT task's own Class 1
    skip stays until G-D3.
8.  Move the TFT's DC and reset into GpioExpander; the display stops using
    `gpio_expander_get_mcp_handle` (the console's register tools still need it).
9.  Docs: `lib/README.md`, the READMEs and REFERENCEs of the libraries involved,
    the layer diagram in [GANTRY_FIRMWARE.md](GANTRY_FIRMWARE.md), and
    `docs/OPEN_ITEMS.md`.

**Gate:** as stage 1, plus the Class 1 rule in
[CONTRIBUTING.md](CONTRIBUTING.md#source-files-and-components): an on-cell
`eiptiming` and `gaptrace` soak with no new Class 1 gaps, and no more MCP23S17
lock failures than the G-D3 baseline.

## Decisions needed

-   **G-D3:** the SPI3 priority ceiling, before stage 2.
-   **PB4:** leave it unconfigured as a spare, or keep it as is (step 4).
-   **`disp_tft_en`:** the TFT-off switch from the Class 1 dropout campaign
    ([main_init_io.cpp:123](/src/main/main_init_io.cpp#L123)); removing it also
    removes a stored setting. Not in this plan unless decided.
-   **TFT hardware chip select:** with `spics_io_num = 32`, ESP-IDF would keep
    each TFT transfer apart from the expander's, and only the DC step would need
    the window. Depends on the ST7789 accepting a chip-select release in the
    middle of a pixel write, the same datasheet check G-D3 names.

## Out of scope

-   W5500 and SPI2: one device, one owner already.
-   The MCP23S17 and GpioExpander split (chip driver and board pin map) stays.

## See also

-   [Open items](docs/OPEN_ITEMS.md): X-12 and G-D3.
-   [Libraries](/lib/README.md), by layer.
