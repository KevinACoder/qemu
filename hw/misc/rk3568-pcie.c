/*
 * Rockchip RK3568 DWC PCIe controller — minimal register stub.
 * See hw/misc/rk3568-pcie.h for the modelling rationale.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "system/memory.h"
#include "hw/misc/rk3568-pcie.h"
#include "hw/core/qdev-properties.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"

/* Region selectors for the per-region register store */
enum Rk3568PcieRegRegion {
    RK3568_PCIE_REG_DBI = 0,
    RK3568_PCIE_REG_APB,
    RK3568_PCIE_REG_PHY_GRF,
    RK3568_PCIE_REG_PHY_MMIO,
};

static GHashTable *rk3568_pcie_table(RK3568PcieDwcState *s, int region)
{
    switch (region) {
    case RK3568_PCIE_REG_DBI:
        return s->dbi_regs;
    case RK3568_PCIE_REG_APB:
        return s->apb_regs;
    case RK3568_PCIE_REG_PHY_GRF:
        return s->phy_grf_regs;
    case RK3568_PCIE_REG_PHY_MMIO:
    default:
        return s->phy_mmio_regs;
    }
}

static uint64_t rk3568_pcie_reg_read(void *opaque, hwaddr offset,
                                     unsigned size, int region)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(opaque);
    gpointer val;

    if (region == RK3568_PCIE_REG_APB &&
        offset == RK3568_PCIE_APB_LTSSM_STATUS) {
        /* Fixed: SMLH_LINKUP | RDLH_LINKUP, LTSSM state L0 */
        return RK3568_PCIE_LTSSM_LINKUP_L0;
    }

    if (region == RK3568_PCIE_REG_PHY_GRF &&
        offset == RK3568_PCIE30PHY_GRF_STATUS0) {
        /* Fixed: PHY ready + SRAM_INIT_DONE (link calibrated) */
        return RK3568_PCIE30PHY_STATUS0_READY;
    }

    if (g_hash_table_lookup_extended(rk3568_pcie_table(s, region),
                                     GUINT_TO_POINTER(offset), NULL, &val)) {
        return GPOINTER_TO_UINT(val);
    }

    /* Unwritten DBI config header word: RC = root port (bridge) */
    if (region == RK3568_PCIE_REG_DBI &&
        offset == RK3568_PCIE_DBI_HDR_WORD) {
        return RK3568_PCIE_DBI_HDR_WORD_RP;
    }

    return 0;
}

static void rk3568_pcie_reg_write(void *opaque, hwaddr offset, uint64_t value,
                                  unsigned size, int region)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(opaque);

    g_hash_table_replace(rk3568_pcie_table(s, region),
                         GUINT_TO_POINTER(offset),
                         GUINT_TO_POINTER((guint)value));

    /* Mirror the unroll iATU CFG viewport (guest FDwPcieConfigAddress) */
    if (region == RK3568_PCIE_REG_DBI &&
        offset >= RK3568_PCIE_ATU_CFG_REGOFF &&
        offset < RK3568_PCIE_ATU_CFG_REGOFF + 0x200) {
        switch (offset - RK3568_PCIE_ATU_CFG_REGOFF) {
        case RK3568_PCIE_ATU_CTRL1_OFF:
            s->atu_cfg_ctrl1 = value;
            break;
        case RK3568_PCIE_ATU_CTRL2_OFF:
            s->atu_cfg_ctrl2 = value;
            break;
        case RK3568_PCIE_ATU_LOWER_TARGET:
            s->atu_cfg_target_lo = value;
            break;
        default:
            break;
        }
    }
}

/*
 * Translate the guest DWC config-window access into a qemu ECAM address.
 * The DWC root port layout used by the standalone driver is: RC = bus 0,
 * single endpoint = bus 1 dev 0. qemu's gpex puts devices at bus 0 dev 1+.
 * Returns 0 on "device absent" (0xFFFFFFFF data).
 */
static bool rk3568_pcie_cfg_translate(RK3568PcieDwcState *s, hwaddr *ecam_off)
{
    uint32_t type = s->atu_cfg_ctrl1 & 0xF;
    uint32_t bus, dev, func;

    if (!(s->atu_cfg_ctrl2 & RK3568_PCIE_ATU_ENABLE) ||
        (type != RK3568_PCIE_ATU_TYPE_CFG0 && type != RK3568_PCIE_ATU_TYPE_CFG1)) {
        return false;
    }

    bus = (s->atu_cfg_target_lo >> 24) & 0xFF;
    dev = (s->atu_cfg_target_lo >> 19) & 0x1F;
    func = (s->atu_cfg_target_lo >> 16) & 0x7;

    if (bus == 0 && dev == 0) {
        *ecam_off = (hwaddr)func << 12;              /* RC itself */
        return true;
    }
    if (bus == 1 && dev == 0) {
        /* Downstream endpoint: qemu has it behind a root port on bus 1
         * (secondary bus 1, dev 0), matching the guest's view exactly.
         */
        *ecam_off = (1UL << 20) | ((hwaddr)func << 12);
        return true;
    }
    return false;
}

static uint64_t rk3568_pcie_cfg_win_read(void *opaque, hwaddr offset,
                                         unsigned size)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(opaque);
    hwaddr ecam_off;
    uint64_t val = 0xFFFFFFFFULL;

    if (rk3568_pcie_cfg_translate(s, &ecam_off)) {
        memory_region_dispatch_read(s->ecam, ecam_off + offset, &val,
                                    MO_32, MEMTXATTRS_UNSPECIFIED);
    }
    return val;
}

static void rk3568_pcie_cfg_win_write(void *opaque, hwaddr offset,
                                      uint64_t value, unsigned size)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(opaque);
    hwaddr ecam_off;

    if (rk3568_pcie_cfg_translate(s, &ecam_off)) {
        memory_region_dispatch_write(s->ecam, ecam_off + offset, value,
                                     MO_32, MEMTXATTRS_UNSPECIFIED);
    }
}

static const MemoryRegionOps rk3568_pcie_cfg_win_ops = {
    .read = rk3568_pcie_cfg_win_read,
    .write = rk3568_pcie_cfg_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

#define DEFINE_REG_OPS(name, region)                                        \
static uint64_t rk3568_pcie_##name##_read(void *opaque, hwaddr offset,      \
                                          unsigned size)                    \
{                                                                           \
    return rk3568_pcie_reg_read(opaque, offset, size, region);              \
}                                                                           \
static void rk3568_pcie_##name##_write(void *opaque, hwaddr offset,         \
                                       uint64_t value, unsigned size)       \
{                                                                           \
    rk3568_pcie_reg_write(opaque, offset, value, size, region);             \
}

DEFINE_REG_OPS(dbi, RK3568_PCIE_REG_DBI)
DEFINE_REG_OPS(apb, RK3568_PCIE_REG_APB)
DEFINE_REG_OPS(phy_grf, RK3568_PCIE_REG_PHY_GRF)
DEFINE_REG_OPS(phy_mmio, RK3568_PCIE_REG_PHY_MMIO)

#define DEFINE_MEM_OPS(name)                                                \
static const MemoryRegionOps rk3568_pcie_##name##_ops = {                   \
    .read = rk3568_pcie_##name##_read,                                      \
    .write = rk3568_pcie_##name##_write,                                    \
    .endianness = DEVICE_LITTLE_ENDIAN,                                     \
    .valid = {                                                              \
        .min_access_size = 4,                                               \
        .max_access_size = 4,                                               \
    },                                                                      \
};

DEFINE_MEM_OPS(dbi)
DEFINE_MEM_OPS(apb)
DEFINE_MEM_OPS(phy_grf)
DEFINE_MEM_OPS(phy_mmio)

static void rk3568_pcie_reset(DeviceState *dev)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(dev);

    g_hash_table_remove_all(s->dbi_regs);
    g_hash_table_remove_all(s->apb_regs);
    g_hash_table_remove_all(s->phy_grf_regs);
    g_hash_table_remove_all(s->phy_mmio_regs);
    s->atu_cfg_ctrl1 = 0;
    s->atu_cfg_ctrl2 = 0;
    s->atu_cfg_target_lo = 0;
}

static void rk3568_pcie_realize(DeviceState *dev, Error **errp)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(dev);

    s->dbi_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->apb_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->phy_grf_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->phy_mmio_regs = g_hash_table_new(g_direct_hash, g_direct_equal);

    memory_region_init_io(&s->iomem_dbi, OBJECT(s), &rk3568_pcie_dbi_ops, s,
                          TYPE_RK3568_PCIE_DWC ".dbi", 4 * MiB);
    memory_region_init_io(&s->iomem_apb, OBJECT(s), &rk3568_pcie_apb_ops, s,
                          TYPE_RK3568_PCIE_DWC ".apb", 64 * KiB);
    memory_region_init_io(&s->iomem_phy_grf, OBJECT(s),
                          &rk3568_pcie_phy_grf_ops, s,
                          TYPE_RK3568_PCIE_DWC ".phy-grf", 16 * KiB);
    memory_region_init_io(&s->iomem_phy_mmio, OBJECT(s),
                          &rk3568_pcie_phy_mmio_ops, s,
                          TYPE_RK3568_PCIE_DWC ".phy-mmio", 64 * KiB);
    memory_region_init_io(&s->iomem_cfg_win, OBJECT(s),
                          &rk3568_pcie_cfg_win_ops, s,
                          TYPE_RK3568_PCIE_DWC ".cfg-win", 1 * MiB);

    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_dbi);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_apb);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_phy_grf);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_phy_mmio);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_cfg_win);
}

static void rk3568_pcie_finalize(Object *obj)
{
    RK3568PcieDwcState *s = RK3568_PCIE_DWC(obj);

    if (s->dbi_regs) {
        g_hash_table_unref(s->dbi_regs);
    }
    if (s->apb_regs) {
        g_hash_table_unref(s->apb_regs);
    }
    if (s->phy_grf_regs) {
        g_hash_table_unref(s->phy_grf_regs);
    }
    if (s->phy_mmio_regs) {
        g_hash_table_unref(s->phy_mmio_regs);
    }
}

static const Property rk3568_pcie_properties[] = {
    DEFINE_PROP_LINK("ecam", RK3568PcieDwcState, ecam,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void rk3568_pcie_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Rockchip RK3568 DWC PCIe controller stub";
    dc->realize = rk3568_pcie_realize;
    device_class_set_legacy_reset(dc, rk3568_pcie_reset);
    device_class_set_props(dc, rk3568_pcie_properties);
}

static const TypeInfo rk3568_pcie_info = {
    .name = TYPE_RK3568_PCIE_DWC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RK3568PcieDwcState),
    .instance_finalize = rk3568_pcie_finalize,
    .class_init = rk3568_pcie_class_init,
};

static void rk3568_pcie_register_types(void)
{
    type_register_static(&rk3568_pcie_info);
}

type_init(rk3568_pcie_register_types)
