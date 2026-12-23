# NativeQcomSpmi

NativeQcomSpmi provides Qualcomm PMIC arbiter v5/v7 register transactions and
peripheral interrupt delivery for UniXNU. Board code supplies MMIO windows, the
execution environment and the PDC/GIC route through `NativeQcomSpmiConfig`.

The controller reads the hardware version, resolves command APIDs and interrupt
APIDs independently, and rejects writes to channels owned by another execution
environment. Reads, writes and masked byte updates run on threads and share one
transaction lock. Each command transfers one through eight bytes within one
peripheral and has a 1000-us completion budget.

`native_qcom_spmi_route` reports the command and interrupt APIDs for a given
SID and peripheral, each owning EE and the presence of a registered callback.
Missing APIDs use -1 with owner 255. The snapshot uses the initialized table
and the interrupt lock without accessing a peripheral or changing routing.
Clients still need to acquire interrupt ownership through registration.
The registered flag also covers a registration in progress.
`native_qcom_spmi_irq_state` snapshots the access and pending words of a
locally owned interrupt channel under the IRQ lock. It leaves latches intact.

One client may register each peripheral. Its callback runs in interrupt context
or synchronously during rearm and must only schedule work. The interrupt handler
masks that peripheral's arbiter access. The worker acknowledges, reads the PMIC
state and rearms after processing. A pending edge at rearm schedules the worker
again. The driver keeps mappings and registrations for the boot lifetime.

`native_qcom_spmi_irq_register` keeps both edges for keys. The
`native_qcom_spmi_irq_register_edges` variant selects separate rising and
falling masks, reserves the peripheral during configuration, and publishes
the callback only after the PMIC has accepted the settings. On failure,
arbiter access stays off after setup begins. Clients that need reversible
configuration save the prior PMIC settings and restore them on their thread.

SM-T733 board addresses and PMIC wiring belong to the device repository's
`package/T733PmicKeys.cpp`. Consumers include NativePmicKeys. Compile the C++
source with the XNU IOKit headers and link the board's `armcpu_spi_attach` API.

License: BSD-2-Clause-Patent. Hardware references are listed in NOTICE.

SM-T733 execution on 2026-10-24 reported version `0x50020000`, 512 APIDs,
EE0, PDC version `0x20304` and INTID513. PON PPID `0x013` resolved to APID100
and GPIO6 PPID `0x18d` to APID134, both owned by EE0. The initial capture
recorded 321 transactions, zero errors and 20 peripheral interrupts.
