#include "Class1Gate.h"
#include "Class1GateCounter.h"

#include "freertos/event_groups.h"
#include "freertos/task.h"

namespace class1gate {
namespace {

Class1Critical g_class1;

// "Class 1 idle" event bit, set on the last exit and cleared on the first
// enter. Polling active() once per tick aliased with the tick-aligned 2 ms
// exchange: when an exchange ran past 1 ms the waiter saw "active" at every
// tick boundary and timed out after 8 ms although SPI was mostly free.
constexpr EventBits_t kClass1IdleBit = BIT0;
StaticEventGroup_t g_idle_events_buf;
EventGroupHandle_t g_idle_events = nullptr;

}  // namespace

void init() {
    if (g_idle_events == nullptr) {
        // Static storage: never freed, so enter/exit may signal it at any time.
        g_idle_events = xEventGroupCreateStatic(&g_idle_events_buf);
        if (!g_class1.active()) {
            xEventGroupSetBits(g_idle_events, kClass1IdleBit);
        }
    }
}

void enter() {
    if (g_class1.enter() && g_idle_events != nullptr) {
        xEventGroupClearBits(g_idle_events, kClass1IdleBit);
    }
}

void leave() {
    if (g_class1.exit() && g_idle_events != nullptr) {
        xEventGroupSetBits(g_idle_events, kClass1IdleBit);
    }
}

bool active() { return g_class1.active(); }

bool waitIdleTicks(TickType_t timeout_ticks) {
    if (!g_class1.active()) {
        return true;
    }
    const TickType_t start = xTaskGetTickCount();
    while (true) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout_ticks) {
            return !g_class1.active();
        }
        if (g_idle_events == nullptr) {
            vTaskDelay(1);  // init() not run yet: old polling fallback
        } else {
            const EventBits_t bits = xEventGroupWaitBits(
                g_idle_events, kClass1IdleBit, pdFALSE, pdTRUE, timeout_ticks - elapsed);
            if (!g_class1.active()) {
                return true;
            }
            if ((bits & kClass1IdleBit) != 0) {
                // Bit left set by an exit that raced a new enter. Clear it, then
                // re-check so a real exit landing in between is not lost.
                xEventGroupClearBits(g_idle_events, kClass1IdleBit);
                if (!g_class1.active()) {
                    xEventGroupSetBits(g_idle_events, kClass1IdleBit);
                    return true;
                }
            }
        }
        if (!g_class1.active()) {
            return true;
        }
    }
}

bool waitIdle(uint32_t timeout_ms) { return waitIdleTicks(pdMS_TO_TICKS(timeout_ms)); }

}  // namespace class1gate

extern "C" void class1_gate_enter(void) { class1gate::enter(); }
extern "C" void class1_gate_exit(void) { class1gate::leave(); }
extern "C" bool class1_gate_active(void) { return class1gate::active(); }
extern "C" bool class1_gate_wait_idle(uint32_t timeout_ms) { return class1gate::waitIdle(timeout_ms); }
