// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "NativeQcomSpmi.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>

extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);

namespace {
struct Window {
    IOMemoryMap *mapping;
    uintptr_t address;
    uint64_t size;
};

/* Peripheral records independent command and interrupt APIDs. Firmware may
 * publish several APIDs for a PPID; only the highest IRQ-owner entry receives
 * its interrupts, while writes use the entry owned by the configured EE.
 */
struct Peripheral {
    int16_t command;
    int16_t interrupt;
    uint8_t writeOwner;
    uint8_t irqOwner;
    uint8_t bits;
    bool configuring;
    NativeQcomSpmiIrq callback;
    void *context;
    uint32_t deliveries;
};

static Window core, channels, observer, interrupts, configuration, pdc;
static NativeQcomSpmiConfig board;
static Peripheral peripherals[4096];
static int16_t apidPpid[1024];
static uint8_t apidOwner[1024];
static IOLock *transactions;
static IOSimpleLock *irqLock;
static uint32_t initState, irqState, version, apids;
static uint32_t channelStride, observerStride, observerEeStride, interruptEeStride;
static uint32_t summaryCount, unclaimedCount, transactionCount, errorCount;

static uint32_t read32(const Window &window, uint32_t offset)
{
    uint32_t result = *reinterpret_cast<volatile uint32_t *>(window.address + offset);
    __asm__ volatile("dmb oshld" ::: "memory");
    return result;
}

static void write32(const Window &window, uint32_t offset, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t *>(window.address + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool map(Window &window, uint64_t base, uint64_t size)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    window.mapping = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(memory);
    window.address = window.mapping ? window.mapping->getVirtualAddress() : 0;
    window.size = size;
    return window.address != 0;
}

static int transfer(uint8_t sid, uint16_t address, uint8_t *bytes, size_t count, bool writing)
{
    if (sid > 15 || !bytes || !count || count > 8 || (address & 255) + count > 256) {
        return -22;
    }
    Peripheral &peripheral = peripherals[(sid << 8) | (address >> 8)];
    if (peripheral.command < 0) {
        return -19;
    }
    if (writing && peripheral.writeOwner != board.ee) {
        return -1;
    }
    Window &window = writing ? channels : observer;
    uint32_t offset = writing ? peripheral.command * channelStride :
        board.ee * observerEeStride + peripheral.command * observerStride;
    if (writing) {
        uint32_t words[2] = {};
        memcpy(words, bytes, count);
        write32(window, offset + 0x10, words[0]);
        if (count > 4) {
            write32(window, offset + 0x14, words[1]);
        }
    }
    write32(window, offset, (writing ? 0 : 1u << 27) |
        ((address & 255) << 4) | (uint32_t)(count - 1));
    ++transactionCount;
    for (unsigned elapsed = 0; elapsed < 1000; ++elapsed) {
        uint32_t status = read32(window, offset + 8);
        if (status & 1) {
            if (status & 14) {
                ++errorCount;
                return (status & 4) ? -1 : -5;
            }
            if (!writing) {
                uint32_t words[2] = {read32(window, offset + 0x18), 0};
                if (count > 4) {
                    words[1] = read32(window, offset + 0x1c);
                }
                memcpy(bytes, words, count);
            }
            return 0;
        }
        IODelay(1);
    }
    ++errorCount;
    return -60;
}

static void interrupt(void *)
{
    ++summaryCount;
    for (unsigned word = 0; word * 32 < apids; ++word) {
        uint32_t pending = read32(interrupts, board.ee * interruptEeStride + word * 4);
        while (pending) {
            unsigned apid = word * 32 + __builtin_ctz(pending);
            pending &= pending - 1;
            if (apid >= apids || apidOwner[apid] != board.ee) {
                continue;
            }
            NativeQcomSpmiIrq callback = nullptr;
            void *context = nullptr;
            IOSimpleLockLock(irqLock);
            write32(channels, apid * channelStride + 0x100, 0);
            int ppid = apidPpid[apid];
            Peripheral *entry = ppid >= 0 ? &peripherals[ppid] : nullptr;
            if (entry && entry->interrupt == (int)apid && entry->callback) {
                callback = entry->callback;
                context = entry->context;
                ++entry->deliveries;
            } else {
                write32(channels, apid * channelStride + 0x108, 0xff);
                ++unclaimedCount;
            }
            IOSimpleLockUnlock(irqLock);
            if (callback) {
                callback(context);
            }
        }
    }
}

static int startInterrupts()
{
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&irqState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&irqState, __ATOMIC_ACQUIRE) == 1) {
            IOSleep(1);
        }
        return irqState == 2 ? 0 : -6;
    }
    int result = -12;
    if (map(pdc, board.pdc, board.pdcSize)) {
        result = armcpu_spi_attach(board.intid, false, interrupt, nullptr, nullptr, nullptr);
        if (!result) {
            uint32_t offset = 0x110 + 4 * board.pdcPin;
            uint32_t pdcVersion = read32(pdc, 0x1000);
            uint32_t value = read32(pdc, offset);
            write32(pdc, offset, (value & ~7u) | 4u |
                (pdcVersion >= 0x30200 ? 8u : 0u));
            if (pdcVersion < 0x30200) {
                offset = 0x10 + 4 * (board.pdcPin / 32);
                write32(pdc, offset, read32(pdc, offset) | (1u << (board.pdcPin % 32)));
            }
            printf("NativeQcomSpmi: PDC version=%x pin=%u INTID=%u\n", pdcVersion, board.pdcPin, board.intid);
        }
    }
    __atomic_store_n(&irqState, result ? 3u : 2u, __ATOMIC_RELEASE);
    return result;
}
} // namespace

extern "C" int native_qcom_spmi_start(const NativeQcomSpmiConfig *config)
{
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&initState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) == 1) {
            IOSleep(1);
        }
        return initState == 2 ? 0 : -6;
    }
    board = *config;
    transactions = IOLockAlloc();
    irqLock = IOSimpleLockAlloc();
    int result = -12;
    if (transactions && irqLock && map(core, board.core, board.coreSize) &&
        map(configuration, board.configuration, board.configurationSize)) {
        version = read32(core, 0);
        bool v7 = version >= 0x70000000 && version < 0x80000000;
        bool v5 = version >= 0x50000000 && version < 0x60000000;
        uint32_t mapOffset = v7 ? 0x2000 : 0x900;
        uint32_t ownerOffset = v7 ? 0 : 0x700;
        apids = v7 ? read32(core, 4) & 0x7ff : (board.coreSize - mapOffset) / 4;
        channelStride = v7 ? 0x1000 : 0x10000;
        observerStride = v7 ? 0x20 : 0x80;
        observerEeStride = v7 ? 0x8000 : 0x10000;
        interruptEeStride = v7 ? 0x1000 : 0x10000;
        result = -22;
        if ((v5 || v7) && apids && apids <= 1024 &&
            mapOffset + apids * 4 <= board.coreSize && ownerOffset + apids * 4 <= board.configurationSize &&
            apids * channelStride <= board.channelsSize &&
            board.ee * observerEeStride + apids * observerStride <= board.observerSize &&
            board.ee * interruptEeStride + ((apids + 31) / 32) * 4 <= board.interruptsSize &&
            map(channels, board.channels, board.channelsSize) &&
            map(observer, board.observer, board.observerSize) &&
            map(interrupts, board.interrupts, board.interruptsSize)) {
            for (unsigned ppid = 0; ppid < 4096; ++ppid) {
                peripherals[ppid].command = -1;
                peripherals[ppid].interrupt = -1;
            }
            for (unsigned apid = 0; apid < apids; ++apid) {
                apidPpid[apid] = -1;
                apidOwner[apid] = 255;
                uint32_t entry = read32(core, mapOffset + apid * 4);
                if (!entry) {
                    continue;
                }
                unsigned ppid = (entry >> 8) & 0xfff;
                unsigned owner = read32(configuration, ownerOffset + apid * 4) & 7;
                apidPpid[apid] = ppid;
                apidOwner[apid] = owner;
                Peripheral &peripheral = peripherals[ppid];
                if (peripheral.command < 0 || owner == board.ee) {
                    peripheral.command = apid;
                    peripheral.writeOwner = owner;
                }
                if (entry & (1u << 24)) {
                    peripheral.interrupt = apid;
                    peripheral.irqOwner = owner;
                }
            }
            result = 0;
        }
    }
    printf("NativeQcomSpmi: version=%x APIDs=%u EE=%u result=%d\n", version, apids, board.ee, result);
    __atomic_store_n(&initState, result ? 3u : 2u, __ATOMIC_RELEASE);
    return result;
}

extern "C" int native_qcom_spmi_route(uint8_t sid, uint8_t peripheral, NativeQcomSpmiRoute *out)
{
    if (!out || sid > 15) {
        return -22;
    }
    *out = {-1, -1, 255, 255, 255, false};
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2) {
        return -6;
    }
    const Peripheral &entry = peripherals[(sid << 8) | peripheral];
    IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
    out->command = entry.command;
    out->interrupt = entry.interrupt;
    out->ee = board.ee;
    if (entry.command >= 0) {
        out->writeOwner = entry.writeOwner;
    }
    if (entry.interrupt >= 0) {
        out->irqOwner = entry.irqOwner;
    }
    out->registered = entry.configuring || entry.callback != nullptr;
    IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    return 0;
}

extern "C" int native_qcom_spmi_irq_state(uint8_t sid, uint8_t peripheral, NativeQcomSpmiIrqState *out)
{
    if (!out || sid > 15) {
        return -22;
    }
    *out = {};
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2) {
        return -6;
    }
    const Peripheral &entry = peripherals[(sid << 8) | peripheral];
    if (entry.interrupt < 0 || entry.irqOwner != board.ee) {
        return -1;
    }
    const uint32_t base = entry.interrupt * channelStride;
    IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
    out->access = read32(channels, base + 0x100);
    out->pending = read32(channels, base + 0x104);
    IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    return 0;
}

extern "C" int native_qcom_spmi_read(uint8_t sid, uint16_t address, void *bytes, size_t count)
{
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2) {
        return -6;
    }
    IOLockLock(transactions);
    int result = transfer(sid, address, static_cast<uint8_t *>(bytes), count, false);
    IOLockUnlock(transactions);
    return result;
}

extern "C" int native_qcom_spmi_write(uint8_t sid, uint16_t address, const void *bytes, size_t count)
{
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2) {
        return -6;
    }
    IOLockLock(transactions);
    int result = transfer(sid, address, const_cast<uint8_t *>(static_cast<const uint8_t *>(bytes)), count, true);
    IOLockUnlock(transactions);
    return result;
}

extern "C" int native_qcom_spmi_update8(uint8_t sid, uint16_t address, uint8_t mask, uint8_t value)
{
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2) {
        return -6;
    }
    IOLockLock(transactions);
    uint8_t byte = 0;
    int result = transfer(sid, address, &byte, 1, false);
    if (!result) {
        byte = (byte & ~mask) | (value & mask);
        result = transfer(sid, address, &byte, 1, true);
    }
    IOLockUnlock(transactions);
    return result;
}

extern "C" int native_qcom_spmi_irq_register(uint8_t sid, uint8_t peripheral, uint8_t bits,
    NativeQcomSpmiIrq callback, void *context)
{
    return native_qcom_spmi_irq_register_edges(sid, peripheral, bits, bits, callback, context);
}

extern "C" int native_qcom_spmi_irq_register_edges(uint8_t sid, uint8_t peripheral, uint8_t rising,
    uint8_t falling, NativeQcomSpmiIrq callback, void *context)
{
    const uint8_t bits = rising | falling;
    if (__atomic_load_n(&initState, __ATOMIC_ACQUIRE) != 2 || sid > 15 || !bits || !callback) {
        return -22;
    }
    Peripheral &entry = peripherals[(sid << 8) | peripheral];
    if (entry.command < 0 || entry.interrupt < 0 || entry.writeOwner != board.ee || entry.irqOwner != board.ee) {
        return -1;
    }
    IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
    if (entry.callback || entry.configuring) {
        IOSimpleLockUnlockEnableInterrupt(irqLock, state);
        return -16;
    }
    entry.configuring = true;
    write32(channels, entry.interrupt * channelStride + 0x100, 0);
    IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    uint16_t base = peripheral << 8;
    int result = native_qcom_spmi_write(sid, base + 0x16, &bits, 1);
    const uint8_t settings[] = {bits, rising, falling};
    for (unsigned i = 0; !result && i < sizeof(settings); ++i) {
        result = native_qcom_spmi_update8(sid, base + 0x11 + i, bits, settings[i]);
    }
    if (!result) {
        result = startInterrupts();
    }
    if (!result && rising != falling) {
        // Clear and enable in one PMIC transaction before any rearm.
        const uint8_t start[] = {bits, bits};
        result = native_qcom_spmi_write(sid, base + 0x14, start, sizeof(start));
    } else if (!result) {
        result = native_qcom_spmi_write(sid, base + 0x14, &bits, 1);
        if (!result) {
            result = native_qcom_spmi_write(sid, base + 0x15, &bits, 1);
        }
    }
    state = IOSimpleLockLockDisableInterrupt(irqLock);
    // Access remains closed until the worker rearms this peripheral.
    // Failed setup must not leave a callable client behind.
    if (!result) {
        entry.bits = bits;
        entry.context = context;
        entry.callback = callback;
    }
    entry.configuring = false;
    IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    printf("NativeQcomSpmi: PPID=%03x command=%d IRQ=%d owner=%u/%u bits=%02x result=%d\n",
        (sid << 8) | peripheral, entry.command, entry.interrupt, entry.writeOwner, entry.irqOwner, bits, result);
    return result;
}

extern "C" int native_qcom_spmi_irq_ack(uint8_t sid, uint8_t peripheral)
{
    if (sid > 15) {
        return -22;
    }
    Peripheral &entry = peripherals[(sid << 8) | peripheral];
    if (!entry.callback) {
        return -19;
    }
    // Clear arbiter first; an edge arriving after the peripheral clear remains pending.
    write32(channels, entry.interrupt * channelStride + 0x108, entry.bits);
    return native_qcom_spmi_write(sid, (peripheral << 8) | 0x14, &entry.bits, 1);
}

extern "C" void native_qcom_spmi_irq_mask(uint8_t sid, uint8_t peripheral)
{
    if (sid > 15 || initState != 2) {
        return;
    }
    Peripheral &entry = peripherals[(sid << 8) | peripheral];
    if (entry.callback) {
        IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
        write32(channels, entry.interrupt * channelStride + 0x100, 0);
        IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    }
}

extern "C" bool native_qcom_spmi_irq_rearm(uint8_t sid, uint8_t peripheral)
{
    if (sid > 15 || initState != 2) {
        return false;
    }
    Peripheral &entry = peripherals[(sid << 8) | peripheral];
    if (!entry.callback) {
        return false;
    }
    IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
    bool pending = (read32(channels, entry.interrupt * channelStride + 0x104) & entry.bits) != 0;
    if (!pending) {
        write32(channels, entry.interrupt * channelStride + 0x100, 1);
    }
    IOSimpleLockUnlockEnableInterrupt(irqLock, state);
    if (pending) {
        entry.callback(entry.context);
    }
    return !pending;
}

extern "C" void native_qcom_spmi_dump(void)
{
    printf("NativeQcomSpmi: version=%x transactions=%u errors=%u summary=%u unclaimed=%u\n",
        version, transactionCount, errorCount, summaryCount, unclaimedCount);
}
