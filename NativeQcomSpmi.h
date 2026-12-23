// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* NativeQcomSpmiConfig describes the board's arbiter windows and PDC route.
 * The controller owns those mappings for the boot lifetime and serializes
 * observer/read-write commands from all PMIC clients with one sleeping lock.
 */
struct NativeQcomSpmiConfig {
    uint64_t core, coreSize;
    uint64_t channels, channelsSize;
    uint64_t observer, observerSize;
    uint64_t interrupts, interruptsSize;
    uint64_t configuration, configurationSize;
    uint64_t pdc, pdcSize;
    uint32_t pdcPin, intid;
    uint8_t ee;
};

typedef void (*NativeQcomSpmiIrq)(void *context);

/* Snapshot the routing table populated at startup. This neither reserves an
 * interrupt nor issues a PMIC transaction. An absent APID is reported as -1.
 */
struct NativeQcomSpmiRoute {
    int16_t command, interrupt;
    uint8_t ee, writeOwner, irqOwner;
    bool registered;
};

/* Only the local interrupt owner can inspect its arbiter channel. This
 * snapshot does not touch the peripheral, clear a latch or enable access.
 */
struct NativeQcomSpmiIrqState {
    uint32_t access, pending;
};

int native_qcom_spmi_start(const struct NativeQcomSpmiConfig *config);
int native_qcom_spmi_route(uint8_t sid, uint8_t peripheral, struct NativeQcomSpmiRoute *out);
int native_qcom_spmi_irq_state(uint8_t sid, uint8_t peripheral, struct NativeQcomSpmiIrqState *out);
int native_qcom_spmi_read(uint8_t sid, uint16_t address, void *bytes, size_t count);
int native_qcom_spmi_write(uint8_t sid, uint16_t address, const void *bytes, size_t count);
int native_qcom_spmi_update8(uint8_t sid, uint16_t address, uint8_t mask, uint8_t value);

/* One client owns the requested interrupt bits of a peripheral. Registration
 * configures both edges and leaves access masked. The callback only wakes a
 * worker. The worker acknowledges the peripheral, reads its state, and rearms.
 * Rearm preserves edges captured while access was masked and delivers them.
 */
int native_qcom_spmi_irq_register(uint8_t sid, uint8_t peripheral, uint8_t bits,
    NativeQcomSpmiIrq callback, void *context);
/* The union of the two masks is the client's set of peripheral bits.
 * A bit present in both masks gets both edges. Callbacks and context must
 * remain valid for the lifetime of the boot, including failed setup.
 */
int native_qcom_spmi_irq_register_edges(uint8_t sid, uint8_t peripheral, uint8_t rising,
    uint8_t falling, NativeQcomSpmiIrq callback, void *context);
int native_qcom_spmi_irq_ack(uint8_t sid, uint8_t peripheral);
void native_qcom_spmi_irq_mask(uint8_t sid, uint8_t peripheral);
bool native_qcom_spmi_irq_rearm(uint8_t sid, uint8_t peripheral);
void native_qcom_spmi_dump(void);

#ifdef __cplusplus
}
#endif
