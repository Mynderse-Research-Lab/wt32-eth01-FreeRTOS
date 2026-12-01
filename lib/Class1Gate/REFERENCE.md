# Class1Gate reference

*[README](/README.md) › [Knowledge transfer](/docs/KNOWLEDGE_TRANSFER.md) ›
[Gantry firmware](/GANTRY_FIRMWARE.md) › [Libraries](/lib/README.md) ›
[Class1Gate](README.md) › Reference*

**Read this when** you need an exact fact: a signature, a unit, a timeout, a key
or a return value.

Public header: `lib/Class1Gate/src/Class1Gate.h`. The nesting counter is
`lib/Class1Gate/src/Class1GateCounter.h`.

## API

```cpp
namespace class1gate {
void init();
void enter();
void leave();
bool active();
bool waitIdle(uint32_t timeout_ms);
bool waitIdleTicks(TickType_t timeout_ticks);
}
```

C callers use `class1_gate_enter`, `class1_gate_exit`, `class1_gate_active` and
`class1_gate_wait_idle`.

Enters nest: the gate is active from the first enter to the matching last leave.
An unmatched leave clamps the count to 0 and reports idle.

## Task and timing

The component starts no task. `waitIdle` blocks on an event-group bit that the
last leave sets; it does not poll. Before `init`, it polls once per tick. `init`
creates the event group in static storage, so enter and leave can signal it at
any time; `spi3::init` calls it.

## Errors

`waitIdle` and `waitIdleTicks` return false when the gate is still active at the
timeout.

## Usage

```cpp
class1_gate_enter();
// Class 1 exchange on SPI2
class1_gate_exit();

if (!class1gate::waitIdle(8)) {
    // give up this SPI3 access
}
```

## See also

-   **Up:** [Class1Gate README](README.md), [Libraries](/lib/README.md).
