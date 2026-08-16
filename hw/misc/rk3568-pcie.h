/*
 * Rockchip RK3568 DWC PCIe controller — minimal register stub.
 *
 * Part of the rk3568_virt machine (bsd_virt_lab P4-2).
 *
 * The real controller is initialized by guest bare-metal drivers
 * (standalone fdwpcie) which:
 *   - write DBI config-space registers (RMW on 0x8BC/0x80C),
 *   - write APB client registers (APB0_CTRL/CLIENT_POWER/...),
 *   - program unroll iATU viewports (dbi + 0x300000 + i*0x200) and poll
 *     the CTRL2 enable bit back,
 *   - poll APB CLIENT_LTSSM_STATUS (+0x300) until SMLH/RDLH link-up and
 *     LTSSM state L0.
 *
 * The actual config-space/MMIO routing is done by the qemu generic ECAM
 * host bridge (gpex), so this stub only needs to:
 *   - accept and store every 32-bit write (read back last value),
 *   - return the fixed "link up @ L0" value 0x00030011 for APB +0x300.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef HW_MISC_RK3568_PCIE_H
#define HW_MISC_RK3568_PCIE_H

#include "hw/core/sysbus.h"

#define TYPE_RK3568_PCIE_DWC "rk3568-pcie-dwc"
OBJECT_DECLARE_SIMPLE_TYPE(RK3568PcieDwcState, RK3568_PCIE_DWC)

/* APB register offsets (rockchip client, TRM Part1 Ch28) */
#define RK3568_PCIE_APB_LTSSM_STATUS   0x300

/* CLIENT_LTSSM_STATUS value: SMLH_LINKUP | RDLH_LINKUP | LTSSM=L0 */
#define RK3568_PCIE_LTSSM_LINKUP_L0    0x00030011U

/* pcie30phy GRF registers (TRM Part1 Ch29; guest fdwpcie init flow) */
#define RK3568_PCIE30PHY_GRF_STATUS0   0x80

/* DBI config header: the RC enumerates as a root port (bridge) so the
 * guest's bus recursion descends to the downstream link. On physical boards
 * U-Boot writes this before the bare-metal payload runs. The guest reads
 * config offsets as 32-bit words (offset & ~3), so header type (byte 0x0E)
 * lives in the word at 0x0C.
 */
#define RK3568_PCIE_DBI_HDR_WORD        0x0C
#define RK3568_PCIE_DBI_HDR_WORD_RP     0x00010000  /* header type = 0x01 */

/* STATUS0 stable-ready value: READY bits (27|26|25|16|14) set, transit
 * bits (30|23|19|18|17) clear, SRAM_INIT_DONE (bit14) set. Matches the
 * documented hardware stable state 0x0E014000.
 */
#define RK3568_PCIE30PHY_STATUS0_READY 0x0E014000U

/*
 * Unroll iATU CFG viewport (guest fdwpcie FDwPcieConfigAddress):
 * the guest programs region FDW_ATU_OB_INDEX_CFG (1) at dbi+0x300200 with
 * TLP address (bus<<24|dev<<19|func<<16) + type CFG0/CFG1 and then accesses
 * the config window (base + offset). We mirror that state and translate the
 * guest's (bus 1, dev 0) root-port layout onto the qemu ECAM (bus 0, dev 1).
 */
#define RK3568_PCIE_ATU_CFG_REGOFF      (0x300200U)
#define RK3568_PCIE_ATU_CTRL1_OFF       (0x00U)
#define RK3568_PCIE_ATU_CTRL2_OFF       (0x04U)
#define RK3568_PCIE_ATU_LOWER_TARGET    (0x14U)
#define RK3568_PCIE_ATU_ENABLE          (1U << 31)
#define RK3568_PCIE_ATU_TYPE_CFG0       0x4U
#define RK3568_PCIE_ATU_TYPE_CFG1       0x5U

struct RK3568PcieDwcState {
    SysBusDevice parent_obj;

    /* region 0: DBI + iATU window (4 MiB); region 1: rockchip APB (64 KiB);
     * region 2: PHY GRF (16 KiB); region 3: PHY MMIO (64 KiB);
     * region 4: DWC config window (1 MiB, maps at the ECAM base)
     */
    MemoryRegion iomem_dbi;
    MemoryRegion iomem_apb;
    MemoryRegion iomem_phy_grf;
    MemoryRegion iomem_phy_mmio;
    MemoryRegion iomem_cfg_win;

    /* qemu gpex ECAM region (pex->mmio) the cfg window dispatches into */
    MemoryRegion *ecam;

    /* last-written 32-bit values, keyed by byte offset (per region) */
    GHashTable *dbi_regs;
    GHashTable *apb_regs;
    GHashTable *phy_grf_regs;
    GHashTable *phy_mmio_regs;

    /* live iATU CFG viewport state (from guest programming) */
    uint32_t atu_cfg_ctrl1;
    uint32_t atu_cfg_ctrl2;
    uint32_t atu_cfg_target_lo;
};

#endif /* HW_MISC_RK3568_PCIE_H */
