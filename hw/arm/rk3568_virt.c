/*
 * Rockchip RK3568 "virt" machine for bare-metal guest development
 * (bsd_virt_lab P4-2).
 *
 * Register-level addresses match the physical RK3568 SoC so that bare-metal
 * board drivers written against the real hardware (standalone rk3568 port)
 * run unmodified:
 *
 *   RAM                   0x00000000 - 0xF0000000 (3840 MiB, like DRAM map)
 *   GICv3 GICD            0xFD400000   (64 KiB)
 *   GICv3 ITS             0xFD440000   (128 KiB)
 *   GICv3 GICR            0xFD460000   (4 x 128 KiB redistributor frames)
 *   UART0/1/2 (DW-APB)    0xFDD50000 / 0xFE650000 / 0xFE660000, 24 MHz,
 *                         INTID 148/149/150
 *   PCIe RC0 (pcie3x2):   ECAM 0xF0000000 (1 MiB), MMIO32 0xF0200000 (30 MiB),
 *                         MMIO64 0x300000000 (1 GiB), DBI 0x3C0800000,
 *                         APB 0xFE280000, INTx INTID 194-197
 *   PCIe RC1 (pcie2x1):   ECAM 0xF4000000 (1 MiB), MMIO32 0xF4200000 (30 MiB),
 *                         MMIO64 0x380000000 (1 GiB), DBI 0x3C0000000,
 *                         APB 0xFE260000, INTx INTID 194-197
 *
 * The PCIe controllers are qemu generic ECAM hosts (gpex); the DWC
 * dbi/APB register blocks are modelled by the rk3568-pcie-dwc stub so
 * guest RC init sequences (link training / iATU programming) complete.
 * All other SoC peripherals (CRU/GRF/PMU/GPIO/SFC/GMAC/...) are
 * unimplemented-device stubs (write ignored / read 0); guest drivers
 * should not rely on their readback for anything but debug.
 *
 * Bare-metal payload boot: no firmware is loaded; use
 *     -device loader,file=payload.bin,addr=0x0a000000,cpu-num=0,force-raw=on
 * (generic-loader sets the reset PC; rk3568 standalone payloads link at
 * CONFIG_IMAGE_LOAD_ADDRESS=0x0a000000).
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "hw/arm/bsa.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/char/serial-mm.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "hw/core/resettable.h"
#include "hw/core/qdev-properties.h"
#include "hw/intc/arm_gicv3.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/intc/arm_gicv3_its_common.h"
#include "hw/misc/rk3568-pcie.h"
#include "hw/misc/unimp.h"
#include "hw/pci-host/gpex.h"
#include "hw/pci/pcie_port.h"
#include "monitor/qdev.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "system/system.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/cpu.h"
#include "target/arm/gtimer.h"

#define RK3568_VIRT_MAX_CPUS   4

/* Physical RK3568 addresses (standalone soc/rk3568/fparameters.h) */
#define RK3568_UART0_BASE      0xFDD50000ULL
#define RK3568_UART1_BASE      0xFE650000ULL
#define RK3568_UART2_BASE      0xFE660000ULL
#define RK3568_UART_CLK_HZ     24000000U

#define RK3568_GICD_BASE       0xFD400000ULL
#define RK3568_ITS_BASE        0xFD440000ULL
#define RK3568_GICR_BASE       0xFD460000ULL
#define RK3568_GICR_SIZE       (RK3568_VIRT_MAX_CPUS * GICV3_REDIST_SIZE)

/* GIC INTIDs (SPI = INTID - 32) */
#define RK3568_UART0_IRQ       148
#define RK3568_UART1_IRQ       149
#define RK3568_UART2_IRQ       150
/* INTx INTIDs: pcie3x2 = 194 (SPI 162), pcie2x1 = 104 (SPI 72),
 * per standalone soc/rk3568/fparameters.h + fdwpcie_g.c
 */
#define RK3568_PCIE3X2_INTA_IRQ 194
#define RK3568_PCIE2X1_INTA_IRQ 104

/* PCIe windows (standalone soc/rk3568/fparameters.h) */
#define RK3568_PCIE_RC0_ECAM       0xF0000000ULL
#define RK3568_PCIE_RC0_MMIO32     0xF0200000ULL
#define RK3568_PCIE_RC0_MMIO64     0x300000000ULL
#define RK3568_PCIE_RC0_DBI        0x3C0800000ULL
#define RK3568_PCIE_RC0_APB        0xFE280000ULL

#define RK3568_PCIE_RC1_ECAM       0xF4000000ULL
#define RK3568_PCIE_RC1_MMIO32     0xF4200000ULL
#define RK3568_PCIE_RC1_MMIO64     0x380000000ULL
#define RK3568_PCIE_RC1_DBI        0x3C0000000ULL
#define RK3568_PCIE_RC1_APB        0xFE260000ULL

#define RK3568_PCIE_ECAM_SIZE      (1 * MiB)      /* bus 0 (ECAM 1 MiB/bus) */
#define RK3568_PCIE_MMIO32_SIZE    (30 * MiB)
#define RK3568_PCIE_MMIO64_SIZE    (1 * GiB)
#define RK3568_PCIE_DBI_SIZE       (4 * MiB)      /* covers unroll iATU */
#define RK3568_PCIE_APB_SIZE       (64 * KiB)

#define RK3568_VIRT_RAM_SIZE       (3840 * MiB)   /* 0x0 - 0xF0000000 */

struct RK3568VirtMachineState {
    MachineState parent_obj;

    DeviceState *gic;

    /* root ports (windows re-applied by the firmware reset handler) */
    PCIDevice *ports[2];
    hwaddr port_mmio32[2];
    hwaddr port_mmio64[2];
};

#define TYPE_RK3568_VIRT_MACHINE MACHINE_TYPE_NAME("rk3568_virt")
OBJECT_DECLARE_SIMPLE_TYPE(RK3568VirtMachineState, RK3568_VIRT_MACHINE)

static void rk3568_virt_create_cpus(MachineState *machine)
{
    int n;

    for (n = 0; n < machine->smp.cpus; n++) {
        Object *cpuobj = object_new(machine->cpu_type);

        /* Board CPUs have affinity 0..3 */
        object_property_set_int(cpuobj, "mp-affinity", n, &error_abort);
        /* Physical rk3568: 24 MHz system counter */
        object_property_set_int(cpuobj, "cntfrq", RK3568_UART_CLK_HZ,
                                &error_abort);
        /* qemu builtin PSCI (physical firmware provides it on the board) */
        object_property_set_int(cpuobj, "psci-conduit",
                                QEMU_PSCI_CONDUIT_SMC, &error_abort);

        if (!qdev_realize(DEVICE(cpuobj), NULL, &error_fatal)) {
            return;
        }
        object_unref(cpuobj);
    }
}

static void rk3568_virt_apply_root_port_config(PCIDevice *port,
                                               hwaddr mmio32_base,
                                               hwaddr mmio64_base);
static void rk3568_virt_register_firmware_reset(RK3568VirtMachineState *vms);

/*
 * Firmware-equivalent board setup applied on every reset (registered first,
 * so it runs after the device/CPU resets): the CPU interface group enables
 * (ICC_IGRPEN0/1) which ATF/OP-TEE sets on the physical board before the
 * payload starts, the distributor group enables, and the root-port bridge
 * windows (device reset would otherwise clear the firmware-style config).
 */
static void rk3568_virt_firmware(void *opaque)
{
    RK3568VirtMachineState *vms = opaque;
    GICv3State *gics;
    MemoryRegion *gicd_mr;
    MemTxAttrs secure = { .secure = true };
    uint64_t ctlr;
    int i;

    if (vms->gic) {
        /*
         * ARM_GICV3() is the TCG type; under KVM the GIC is kvm-arm-gicv3
         * (parent arm-gicv3-common), so cast through the common type. The
         * ICC_IGRPEN pokes below are qemu-side state only (in-kernel vGIC
         * CPUIF is handled by kvm_arm_gicv3_put; the guest driver also
         * self-enables ICC_IGRPEN1 at EL1).
         */
        gics = ARM_GICV3_COMMON(vms->gic);
        for (i = 0; i < gics->num_cpu; i++) {
            gics->cpu[i].icc_igrpen[GICV3_G0] = 1;
            gics->cpu[i].icc_igrpen[GICV3_G1] = 1;
            gics->cpu[i].icc_igrpen[GICV3_G1NS] = 1;
        }
        gicd_mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(vms->gic), 0);
        memory_region_dispatch_read(gicd_mr, 0, &ctlr, MO_32, secure);
        ctlr |= (1U << 0) | (1U << 1);      /* EN_GRP0 | EN_GRP1NS */
        memory_region_dispatch_write(gicd_mr, 0, ctlr, MO_32, secure);
    }

    for (i = 0; i < 2; i++) {
        rk3568_virt_apply_root_port_config(vms->ports[i],
                                           vms->port_mmio32[i],
                                           vms->port_mmio64[i]);
    }
}

static void rk3568_virt_create_gic(RK3568VirtMachineState *vms)
{
    MachineState *machine = MACHINE(vms);
    MemoryRegion *sysmem = get_system_memory();
    unsigned int smp_cpus = machine->smp.cpus;
    SysBusDevice *gicbusdev;
    const char *gictype;
    QList *redist_region_count;
    DeviceState *itsdev;
    int i;

    gictype = gicv3_class_name();

    vms->gic = qdev_new(gictype);
    qdev_prop_set_uint32(vms->gic, "revision", 3);
    qdev_prop_set_uint32(vms->gic, "num-cpu", smp_cpus);
    qdev_prop_set_uint32(vms->gic, "num-irq", 256 + 32);
    /*
     * Physical RK3568 boots with GICD_CTLR.DS=1 (single security state,
     * configured by ATF/OP-TEE): run the GIC without security extensions,
     * which is the equivalent static configuration. With security
     * extensions enabled the distributor's group registers are
     * Secure-only, so the payload's SPI setup (IGROUPR/priority/enable)
     * would be silently ignored and SPIs never delivered at EL1.
     */
    qdev_prop_set_bit(vms->gic, "has-security-extensions", false);
    /*
     * Physical RK3568 boots with the CPU interface group enables already
     * set (ATF/OP-TEE; the payload skips ICC_IGRPEN writes). Model that as
     * the GIC's reset state.
     */
    qdev_prop_set_bit(vms->gic, "igrpen-reset", true);

    redist_region_count = qlist_new();
    qlist_append_int(redist_region_count, smp_cpus);
    qdev_prop_set_array(vms->gic, "redist-region-count",
                        redist_region_count);

    object_property_set_link(OBJECT(vms->gic), "sysmem",
                             OBJECT(sysmem), &error_fatal);
    qdev_prop_set_bit(vms->gic, "has-lpi", true);

    gicbusdev = SYS_BUS_DEVICE(vms->gic);
    sysbus_realize_and_unref(gicbusdev, &error_fatal);
    sysbus_mmio_map(gicbusdev, 0, RK3568_GICD_BASE);
    sysbus_mmio_map(gicbusdev, 1, RK3568_GICR_BASE);

    /*
     * The GIC realize is what registers the CPUIF cpregs whose resetfn
     * (arm_gicv3_icc_reset) seeds the qemu-side ICC_SRE_EL1/IGRPEN state.
     * This machine has no arm_load_kernel() (no -kernel path), and the
     * generic-loader reset only calls cpu_reset() on the cpu-num=0 target,
     * so the remaining vcpus never get a post-GIC CPUIF reset. Under KVM
     * the GIC reset_hold then pushes ICC_SRE_EL1=0 into the in-kernel vGIC
     * via kvm_arm_gicv3_put(), which the kernel rejects (set_gic_sre
     * requires the SRE bit) and qemu aborts. Reset every vcpu once after
     * the GIC realize -- the same semantics arm_load_kernel's do_cpu_reset
     * registration provides.
     */
    for (i = 0; i < smp_cpus; i++) {
        cpu_reset(qemu_get_cpu(i));
    }

    /* ITS: arm-gicv3-its (TCG) / arm-gicv3-its-kvm (KVM in-kernel irqchip) */
    itsdev = qdev_new(its_class_name());
    object_property_set_link(OBJECT(itsdev), "parent-gicv3", OBJECT(vms->gic),
                             &error_abort);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(itsdev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(itsdev), 0, RK3568_ITS_BASE);

    for (i = 0; i < smp_cpus; i++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(i));
        int intidbase = 256 + i * GIC_INTERNAL;
        int irq;

        /* Generic timer PPI wiring, identical to physical RK3568 */
        const int timer_irq[] = {
            [GTIMER_PHYS] = ARCH_TIMER_NS_EL1_IRQ,
            [GTIMER_VIRT] = ARCH_TIMER_VIRT_IRQ,
            [GTIMER_HYP]  = ARCH_TIMER_NS_EL2_IRQ,
            [GTIMER_SEC]  = ARCH_TIMER_S_EL1_IRQ,
            [GTIMER_HYPVIRT] = ARCH_TIMER_NS_EL2_VIRT_IRQ,
            [GTIMER_S_EL2_PHYS] = ARCH_TIMER_S_EL2_IRQ,
            [GTIMER_S_EL2_VIRT] = ARCH_TIMER_S_EL2_VIRT_IRQ,
        };

        for (irq = 0; irq < ARRAY_SIZE(timer_irq); irq++) {
            qdev_connect_gpio_out(cpudev, irq,
                                  qdev_get_gpio_in(vms->gic,
                                                   intidbase + timer_irq[irq]));
        }

        qdev_connect_gpio_out_named(cpudev, "gicv3-maintenance-interrupt", 0,
                                    qdev_get_gpio_in(vms->gic,
                                                     intidbase
                                                     + ARCH_GIC_MAINT_IRQ));

        qdev_connect_gpio_out_named(cpudev, "pmu-interrupt", 0,
                                    qdev_get_gpio_in(vms->gic,
                                                     intidbase
                                                     + VIRTUAL_PMU_IRQ));

        sysbus_connect_irq(gicbusdev, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbusdev, i + smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(gicbusdev, i + 2 * smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(gicbusdev, i + 3 * smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }
}

static void rk3568_virt_create_uart(RK3568VirtMachineState *vms,
                                    hwaddr base, int irq_intid,
                                    int chardev_idx)
{
    MemoryRegion *sysmem = get_system_memory();
    qemu_irq irq = qdev_get_gpio_in(vms->gic, irq_intid - 32);

    /*
     * DW-APB UART (16550 compatible, 32-bit register stride = regshift 2,
     * 24 MHz baud clock). UART2 is the board debug console and is wired to
     * the default serial chardev for convenience.
     */
    serial_mm_init(sysmem, base, 2, irq, RK3568_UART_CLK_HZ,
                   serial_hd(chardev_idx), DEVICE_LITTLE_ENDIAN);
}

static void rk3568_virt_apply_root_port_config(PCIDevice *port,
                                               hwaddr mmio32_base,
                                               hwaddr mmio64_base)
{
    hwaddr mmio32_end = mmio32_base + RK3568_PCIE_MMIO32_SIZE;
    hwaddr mmio64_end = mmio64_base + RK3568_PCIE_MMIO64_SIZE;
    uint16_t cmd;

    if (!port) {
        return;
    }

    pci_set_byte(port->config + PCI_SECONDARY_BUS, 1);
    pci_set_byte(port->config + PCI_SUBORDINATE_BUS, 1);
    cmd = pci_get_word(port->config + PCI_COMMAND);
    pci_set_word(port->config + PCI_COMMAND,
                 cmd | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
    pci_set_word(port->config + PCI_MEMORY_BASE,
                 (mmio32_base >> 16) & 0xFFF0);
    pci_set_word(port->config + PCI_MEMORY_LIMIT,
                 (((mmio32_end - 1) >> 16) & 0xFFF0) | 0xF);
    pci_set_word(port->config + PCI_PREF_MEMORY_BASE,
                 ((mmio64_base >> 16) & 0xFFF0) | 0x1);   /* 64-bit window */
    pci_set_word(port->config + PCI_PREF_MEMORY_LIMIT,
                 (((mmio64_end - 1) >> 16) & 0xFFF0) | 0xF);
    pci_set_long(port->config + PCI_PREF_BASE_UPPER32, mmio64_base >> 32);
    pci_set_long(port->config + PCI_PREF_LIMIT_UPPER32,
                 (mmio64_end - 1) >> 32);
    pci_bridge_update_mappings(PCI_BRIDGE(port));
}

static void rk3568_virt_create_root_port(RK3568VirtMachineState *vms,
                                         int index, PCIBus *root_bus,
                                         const char *port_id,
                                         uint8_t chassis,
                                         hwaddr mmio32_base,
                                         hwaddr mmio64_base)
{
    PCIDevice *port = PCI_DEVICE(qdev_new("pcie-root-port"));

    qdev_set_id(DEVICE(port), g_strdup(port_id), &error_fatal);
    qdev_prop_set_uint8(DEVICE(port), "chassis", chassis);
    qdev_realize(DEVICE(port), BUS(root_bus), &error_fatal);

    vms->ports[index] = port;
    vms->port_mmio32[index] = mmio32_base;
    vms->port_mmio64[index] = mmio64_base;
    rk3568_virt_apply_root_port_config(port, mmio32_base, mmio64_base);
}

static MemoryRegion *rk3568_virt_create_pcie(RK3568VirtMachineState *vms,
                                             const char *bus_name,
                                             const char *port_id,
                                             uint8_t chassis, int port_index,
                                             hwaddr ecam_base,
                                             hwaddr mmio32_base,
                                             hwaddr mmio64_base,
                                             int intx_spi)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *mmio_alias, *mmio_reg;
    MemoryRegion *ecam_reg;
    MemoryRegion *high_mmio_alias;
    DeviceState *dev;
    int i;

    dev = qdev_new(TYPE_GPEX_HOST);
    qdev_prop_set_string(dev, "bus-name", bus_name);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);

    /*
     * The ECAM region (mmio 0) is NOT mapped into system memory: the guest
     * DWC backend reaches downstream config space through its iATU CFG
     * window (at the ECAM base address), which is modelled by the
     * rk3568-pcie-dwc stub's cfg-win region and dispatched into the ECAM
     * region directly.
     */
    ecam_reg = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);

    /* MMIO32 window: 1:1 mapping so guest BARs are reached at their
     * physical addresses (0xF0200000/0xF4200000).
     */
    mmio_alias = g_new0(MemoryRegion, 1);
    mmio_reg = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 1);
    memory_region_init_alias(mmio_alias, OBJECT(dev), "pcie-mmio32",
                             mmio_reg, mmio32_base, RK3568_PCIE_MMIO32_SIZE);
    memory_region_add_subregion(sysmem, mmio32_base, mmio_alias);

    /* MMIO64 window: 1:1 mapping (0x300000000/0x380000000) */
    high_mmio_alias = g_new0(MemoryRegion, 1);
    memory_region_init_alias(high_mmio_alias, OBJECT(dev), "pcie-mmio64",
                             mmio_reg, mmio64_base, RK3568_PCIE_MMIO64_SIZE);
    memory_region_add_subregion(sysmem, mmio64_base, high_mmio_alias);

    /* INTx A-D -> the RC's single legacy GIC SPI; physical RK3568 wires all
     * four INTx lines to the same GIC interrupt, so the gpex swizzle
     * (slot+pin % 4) must not matter.
     */
    for (i = 0; i < PCI_NUM_PINS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                           qdev_get_gpio_in(vms->gic, intx_spi));
        gpex_set_irq_num(GPEX_HOST(dev), i, intx_spi);
    }

    /*
     * Root port with a single downstream link on bus 1, as platform
     * firmware would configure it. This makes qemu's PCI topology match
     * the guest DWC root-port view (endpoint = 01:00.0), so the PCIe
     * requester ID carried by MSI/MSI-X writes equals the ITS device ID
     * the bare-metal driver programs (bus 1, dev 0 = 0x100).
     */
    rk3568_virt_create_root_port(vms, port_index,
                                 PCI_HOST_BRIDGE(dev)->bus, port_id, chassis,
                                 mmio32_base, mmio64_base);

    return ecam_reg;
}

static void rk3568_virt_create_pcie_dwc(MemoryRegion *ecam_reg,
                                        hwaddr ecam_base,
                                        hwaddr dbi_base, hwaddr apb_base,
                                        hwaddr phy_grf_base,
                                        hwaddr phy_mmio_base)
{
    DeviceState *dev = qdev_new(TYPE_RK3568_PCIE_DWC);

    object_property_set_link(OBJECT(dev), "ecam", OBJECT(ecam_reg),
                             &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, dbi_base);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, apb_base);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, phy_grf_base);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, phy_mmio_base);
    /* DWC config window sits at the physical ECAM base address */
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 4, ecam_base);
}

static void rk3568_virt_init(MachineState *machine)
{
    RK3568VirtMachineState *vms = RK3568_VIRT_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();

    /* Board-firmware setup: applied in the resettable EXIT phase, which
     * runs after all device/CPU resets (their legacy reset handlers cannot
     * be ordered after the device tree).
     */
    rk3568_virt_register_firmware_reset(vms);

    if (machine->ram_size > RK3568_VIRT_RAM_SIZE) {
        error_report("rk3568_virt: ram size must not exceed %lu MiB",
                     RK3568_VIRT_RAM_SIZE / MiB);
        exit(1);
    }

    if (machine->smp.cpus > RK3568_VIRT_MAX_CPUS) {
        error_report("rk3568_virt: max %d CPUs supported",
                     RK3568_VIRT_MAX_CPUS);
        exit(1);
    }

    rk3568_virt_create_cpus(machine);

    /* RAM: 0x0 - 0xF0000000 (physical RK3568 DRAM hole layout) */
    memory_region_add_subregion(sysmem, 0, machine->ram);

    /* Everything below GICD (PMU/DDR/etc.) */
    create_unimplemented_device("rk3568-pmu", 0xFD000000, 4 * MiB);
    /* GICD 0xFD400000 (64 KiB) mapped by the GIC device */
    create_unimplemented_device("rk3568-gic-gap", 0xFD410000, 0x30000);
    /* GICR ends 0xFD4E0000; ITS at 0xFD440000 */
    create_unimplemented_device("rk3568-soc-mid", 0xFD4E0000, 0x720000);
    /* GRF/PMUGRF/PMUCRU/CRU (hiword writes from guest drivers), split
     * around the two PHY GRF blocks modelled by the PCIe stub devices */
    create_unimplemented_device("rk3568-grf-cru", 0xFDC00000, 0x90000);
    /* RC1 (combphy2) PHY GRF 0xFDC90000 (16 KiB) */
    create_unimplemented_device("rk3568-grf-mid", 0xFDC94000, 0x24000);
    /* RC0 (pcie30phy) PHY GRF 0xFDCB8000 (16 KiB) */
    create_unimplemented_device("rk3568-grf-tail", 0xFDCBC000, 0x94000);
    /* UART0 0xFDD50000 (32 B) */
    create_unimplemented_device("rk3568-soc-low", 0xFDD50020, 0x50FE0);
    /* RC1 APB 0xFE260000 */
    create_unimplemented_device("rk3568-apb-gap", 0xFE270000, 0x10000);
    /* RC0 APB 0xFE280000 */
    /* SFC/SD/eMMC/GMAC/etc. */
    create_unimplemented_device("rk3568-sfc-gmac", 0xFE290000, 0x3C0000);
    /* UART1 0xFE650000 (32 B) */
    create_unimplemented_device("rk3568-soc-high", 0xFE650020, 0xFE0);
    /* UART2 0xFE660000 (32 B); combphy2 PHY MMIO 0xFE840000 and pcie30phy
     * MMIO 0xFE8C0000 are modelled by the PCIe stub devices */
    create_unimplemented_device("rk3568-gpio2-usb", 0xFE660020, 0x1DFFE0);
    create_unimplemented_device("rk3568-phy-mmio-gap", 0xFE850000, 0x70000);
    create_unimplemented_device("rk3568-soc-top", 0xFE8D0000, 0x330000);

    rk3568_virt_create_gic(vms);

    /* UARTs: physical order created, UART2 wired to the default chardev */
    rk3568_virt_create_uart(vms, RK3568_UART0_BASE, RK3568_UART0_IRQ, 1);
    rk3568_virt_create_uart(vms, RK3568_UART1_BASE, RK3568_UART1_IRQ, 2);
    rk3568_virt_create_uart(vms, RK3568_UART2_BASE, RK3568_UART2_IRQ, 0);

    /* PCIe RC0 = pcie3x2, RC1 = pcie2x1 */
    MemoryRegion *ecam0 = rk3568_virt_create_pcie(vms, "pcie.0", "pcie.0rp",
                                                  0, 0,
                                                  RK3568_PCIE_RC0_ECAM,
                                                  RK3568_PCIE_RC0_MMIO32,
                                                  RK3568_PCIE_RC0_MMIO64,
                                                  RK3568_PCIE3X2_INTA_IRQ - 32);
    MemoryRegion *ecam1 = rk3568_virt_create_pcie(vms, "pcie.1", "pcie.1rp",
                                                  1, 1,
                                                  RK3568_PCIE_RC1_ECAM,
                                                  RK3568_PCIE_RC1_MMIO32,
                                                  RK3568_PCIE_RC1_MMIO64,
                                                  RK3568_PCIE2X1_INTA_IRQ - 32);

    rk3568_virt_create_pcie_dwc(ecam0, RK3568_PCIE_RC0_ECAM,
                                RK3568_PCIE_RC0_DBI, RK3568_PCIE_RC0_APB,
                                0xFDCB8000, 0xFE8C0000);
    rk3568_virt_create_pcie_dwc(ecam1, RK3568_PCIE_RC1_ECAM,
                                RK3568_PCIE_RC1_DBI, RK3568_PCIE_RC1_APB,
                                0xFDC90000, 0xFE840000);
}

static void rk3568_virt_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Rockchip RK3568 Virtual Machine";
    mc->init = rk3568_virt_init;
    mc->max_cpus = RK3568_VIRT_MAX_CPUS;
    mc->min_cpus = 1;
    mc->default_cpus = RK3568_VIRT_MAX_CPUS;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a55");
    mc->default_ram_size = RK3568_VIRT_RAM_SIZE;
    mc->default_ram_id = "rk3568_virt.ram";
}

#define TYPE_RK3568_VIRT_RESET "rk3568-virt-reset"
OBJECT_DECLARE_SIMPLE_TYPE(RK3568VirtReset, RK3568_VIRT_RESET)

struct RK3568VirtReset {
    Object parent_obj;
    ResettableState reset_state;
    RK3568VirtMachineState *vms;
};

static ResettableState *rk3568_virt_reset_get_state(Object *obj)
{
    return &RK3568_VIRT_RESET(obj)->reset_state;
}

static void rk3568_virt_reset_exit(Object *obj, ResetType type)
{
    rk3568_virt_firmware(RK3568_VIRT_RESET(obj)->vms);
}

static void rk3568_virt_reset_class_init(ObjectClass *klass, const void *data)
{
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->get_state = rk3568_virt_reset_get_state;
    rc->phases.exit = rk3568_virt_reset_exit;
}

static const TypeInfo rk3568_virt_reset_info = {
    .name = TYPE_RK3568_VIRT_RESET,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(RK3568VirtReset),
    .class_init = rk3568_virt_reset_class_init,
    .interfaces = (InterfaceInfo[]) {
        { TYPE_RESETTABLE_INTERFACE },
        { },
    },
};

static void rk3568_virt_register_firmware_reset(RK3568VirtMachineState *vms)
{
    RK3568VirtReset *r = RK3568_VIRT_RESET(object_new(TYPE_RK3568_VIRT_RESET));

    r->vms = vms;
    qemu_register_resettable(OBJECT(r));
}

static const TypeInfo rk3568_virt_machine_info = {
    .name = TYPE_RK3568_VIRT_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(RK3568VirtMachineState),
    .class_init = rk3568_virt_machine_class_init,
    .interfaces = aarch64_machine_interfaces,
};

static void rk3568_virt_machine_register_types(void)
{
    type_register_static(&rk3568_virt_reset_info);
    type_register_static(&rk3568_virt_machine_info);
}

type_init(rk3568_virt_machine_register_types)
