#ifndef CLASS1_GATE_H
#define CLASS1_GATE_H

#include "freertos/FreeRTOS.h"

#include <stdbool.h>
#include <stdint.h>

/**
 * @file Class1Gate.h
 * @brief The Class 1 exchange flag and the wait for it to clear.
 *
 * The EtherNet/IP scanner enters before each Class 1 exchange on SPI2 and
 * leaves after it. Work that must not run during an exchange, such as SPI3
 * access, waits until the gate is idle. Enters nest; the gate is idle once
 * every enter has its leave.
 */

#ifdef __cplusplus
namespace class1gate {

/// Create the idle event. Before init(), waitIdle polls once per tick.
void init();
void enter();
void leave();
bool active();
/// Wait (event-driven) until the gate is idle. Returns false on timeout.
bool waitIdle(uint32_t timeout_ms);
/// waitIdle with the timeout in ticks.
bool waitIdleTicks(TickType_t timeout_ticks);

}  // namespace class1gate

extern "C" {
#endif

void class1_gate_enter(void);
void class1_gate_exit(void);
bool class1_gate_active(void);
bool class1_gate_wait_idle(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  // CLASS1_GATE_H
