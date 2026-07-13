#include <map>

#include "design_utils.h"
#include "log.h"
#include "nextpnr.h"

#define HIMBAECHEL_CONSTIDS "uarch/gowin/constids.inc"
#include "himbaechel_constids.h"
#include "himbaechel_helpers.h"

#include "gowin.h"
#include "gowin_utils.h"
#include "pack.h"

#include <cinttypes>

NEXTPNR_NAMESPACE_BEGIN

// ===================================
// Global set/reset
// ===================================
void GowinPacker::pack_gsr(void)
{
    log_info("Pack GSR...\n");

    bool user_gsr = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;

        if (ci.type == id_GSR) {
            user_gsr = true;
            break;
        }
    }
    if (!user_gsr) {
        // make default GSR
        auto gsr_cell = std::make_unique<CellInfo>(ctx, id_GSR, id_GSR);
        gsr_cell->addInput(id_GSRI);
        gsr_cell->connectPort(id_GSRI, ctx->nets.at(ctx->id("$PACKER_VCC")).get());
        ctx->cells[gsr_cell->name] = std::move(gsr_cell);
    }
    if (ctx->verbose) {
        if (user_gsr) {
            log_info("Have user GSR\n");
        } else {
            log_info("No user GSR. Make one.\n");
        }
    }
}

// ===================================
// Pin function configuration via wires
// ===================================
void GowinPacker::pack_pincfg(void)
{
    if (!gwu.has_PINCFG()) {
        return;
    }
    log_info("Pack PINCFG...\n");

    auto pincfg_cell = std::make_unique<CellInfo>(ctx, id_PINCFG, id_PINCFG);

    const int pin_cnt = gwu.has_I2CCFG() ? 5 : 4;
    for (int i = 0; i < pin_cnt; ++i) {
        IdString port = ctx->idf("UNK%d_VCC", i);
        pincfg_cell->addInput(port);
        if (i && gwu.need_CFGPINS_INVERSION()) {
            pincfg_cell->connectPort(port, ctx->nets.at(ctx->id("$PACKER_GND")).get());
        } else {
            pincfg_cell->connectPort(port, ctx->nets.at(ctx->id("$PACKER_VCC")).get());
        }
    }

    const ArchArgs &args = ctx->args;

    pincfg_cell->addInput(id_SSPI);
    if (args.options.count("sspi_as_gpio")) {
        pincfg_cell->connectPort(id_SSPI, ctx->nets.at(ctx->id("$PACKER_VCC")).get());
        pincfg_cell->setParam(id_SSPI, 1);
    } else {
        pincfg_cell->connectPort(id_SSPI, ctx->nets.at(ctx->id("$PACKER_GND")).get());
    }

    if (gwu.has_I2CCFG()) {
        pincfg_cell->addInput(id_I2C);
        if (args.options.count("i2c_as_gpio")) {
            pincfg_cell->connectPort(id_I2C, ctx->nets.at(ctx->id("$PACKER_VCC")).get());
            pincfg_cell->setParam(id_I2C, 1);
        } else {
            pincfg_cell->connectPort(id_I2C, ctx->nets.at(ctx->id("$PACKER_GND")).get());
        }
    }
    ctx->cells[pincfg_cell->name] = std::move(pincfg_cell);
}

// ===================================
// Global power regulator
// ===================================
void GowinPacker::pack_bandgap(void)
{
    if (!gwu.has_BANDGAP()) {
        return;
    }
    log_info("Pack BANDGAP...\n");

    bool user_bandgap = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;

        if (ci.type == id_BANDGAP) {
            user_bandgap = true;
            break;
        }
    }
    if (!user_bandgap) {
        // make default BANDGAP
        auto bandgap_cell = std::make_unique<CellInfo>(ctx, id_BANDGAP, id_BANDGAP);
        bandgap_cell->addInput(id_BGEN);
        bandgap_cell->connectPort(id_BGEN, ctx->nets.at(ctx->id("$PACKER_VCC")).get());
        ctx->cells[bandgap_cell->name] = std::move(bandgap_cell);
    }
    if (ctx->verbose) {
        if (user_bandgap) {
            log_info("Have user BANDGAP\n");
        } else {
            log_info("No user BANDGAP. Make one.\n");
        }
    }
}

// ===================================
// Replace INV with LUT
// ===================================
void GowinPacker::pack_inv(void)
{
    log_info("Pack INV...\n");

    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;

        if (ci.type == id_INV) {
            ci.type = id_LUT4;
            ci.renamePort(id_O, id_F);
            ci.renamePort(id_I, id_I3); // use D - it's simple for INIT
            ci.params[id_INIT] = Property(0x00ff);
        }
    }
}

// ===================================
// PLL
// ===================================
void GowinPacker::pack_pll(void)
{
    log_info("Pack PLL...\n");

    pool<BelId> used_pll_bels;

    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;

        if (ci.type.in(id_rPLL, id_PLLVR, id_PLLA)) {
            gwu.remove_brackets(&ci);

            if (ci.attrs.count(id_BEL)) {
                BelId requested = ctx->getBelByNameStr(ci.attrs.at(id_BEL).as_string());
                if (requested == BelId() || !ctx->isValidBelForCellType(ci.type, requested)) {
                    log_error("PLL %s has invalid BEL constraint '%s'.\n", ctx->nameOf(&ci),
                              ci.attrs.at(id_BEL).as_string().c_str());
                }
                ci.unsetAttr(id_BEL);
                if (!ctx->checkBelAvail(requested)) {
                    log_error("PLL resource %s required by %s is already occupied by %s.\n", ctx->nameOfBel(requested),
                              ctx->nameOf(&ci), ctx->nameOf(ctx->getBoundBelCell(requested)));
                }
                used_pll_bels.insert(requested);
                ctx->bindBel(requested, &ci, PlaceStrength::STRENGTH_LOCKED);
            }

            // If CLKIN is connected to a special pin, then it makes sense
            // to try to place the PLL so that it uses a direct connection
            // to this pin.
            if (ci.bel == BelId()) {
                NetInfo *ni = ci.getPort(id_CLKIN);
                if (ni && ni->driver.cell && ni->driver.cell->bel != BelId()) {
                    BelId pll_bel = gwu.get_pll_bel(ni->driver.cell->bel, id_CLKIN_T);
                    if (ctx->debug) {
                        log_info("PLL clkin driver:%s at %s, PLL bel:%s\n", ctx->nameOf(ni->driver.cell),
                                 ctx->getBelName(ni->driver.cell->bel).str(ctx).c_str(),
                                 pll_bel != BelId() ? ctx->getBelName(pll_bel).str(ctx).c_str() : "NULL");
                    }
                    if (pll_bel != BelId() && used_pll_bels.count(pll_bel) == 0) {
                        used_pll_bels.insert(pll_bel);
                        ctx->bindBel(pll_bel, &ci, PlaceStrength::STRENGTH_LOCKED);
                        ci.disconnectPort(id_CLKIN);
                        ci.setParam(id_INSEL, std::string("CLKIN0"));
                    }
                }
            }
        }
    }
}

// ===================================
// ADC
// ===================================
void GowinPacker::pack_adc(void)
{
    log_info("Pack ADC...\n");

    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;

        if (is_adc(&ci)) {
            gwu.remove_brackets(&ci);
        }
    }
}

// ===================================
// HCLK -- CLKDIV and CLKDIV2 for now
// ===================================
void GowinPacker::pack_hclk(void)
{
    log_info("Pack HCLK cells...\n");

    for (auto &cell : ctx->cells) {
        auto ci = cell.second.get();
        if (ci->type != id_CLKDIV)
            continue;
        NetInfo *hclk_in = ci->getPort(id_HCLKIN);
        if (hclk_in) {
            CellInfo *this_driver = hclk_in->driver.cell;
            if (this_driver && this_driver->type == id_CLKDIV2) {
                NetInfo *out = this_driver->getPort(id_CLKOUT);
                if (out->users.entries() > 1) {
                    // We could do as the IDE does sometimes and replicate the CLKDIV2 cell
                    // as many times as we need. For now, we keep things simple
                    log_error("CLKDIV2 that drives CLKDIV should drive no other cells\n");
                }
                ci->cluster = ci->name;
                this_driver->cluster = ci->name;
                ci->constr_children.push_back(this_driver);
                this_driver->constr_x = 0;
                this_driver->constr_y = 0;
                this_driver->constr_z = BelZ::CLKDIV2_0_Z - BelZ::CLKDIV_0_Z;
                this_driver->constr_abs_z = false;
            }
        }
    }
}

// ===================================
// DLLDLY
// ===================================
void GowinPacker::pack_dlldly(void)
{
    log_info("Pack DLLDLYs...\n");

    for (auto &cell : ctx->cells) {
        auto ci = cell.second.get();
        if (ci->type != id_DLLDLY)
            continue;
        NetInfo *clkin_net = ci->getPort(id_CLKIN);
        NetInfo *clkout_net = ci->getPort(id_CLKOUT);
        if (clkin_net == nullptr || clkout_net == nullptr) {
            log_error("%s cell has unconnected CLKIN or CLKOUT pins.\n", ctx->nameOf(ci));
        }
        CellInfo *clk_src = clkin_net->driver.cell;
        if (!is_io(clk_src)) {
            log_error("Clock source for DLLDLY %s is not IO: %s.\n", ctx->nameOf(ci), ctx->nameOf(clk_src));
        }
        // DLLDLY placement is fixed
        BelId io_bel = clk_src->bel;
        BelId dlldly_bel = gwu.get_dlldly_bel(io_bel);
        if (dlldly_bel == BelId()) {
            log_error("Can't use IO %s as input for DLLDLY %s.\n", ctx->nameOf(clk_src), ctx->nameOf(ci));
        }
        if (ctx->verbose) {
            log_info("  pack %s to use clock pin at %s\n", ctx->nameOf(ci), ctx->nameOfBel(io_bel));
        }
        ctx->bindBel(dlldly_bel, ci, STRENGTH_LOCKED);
        gwu.remove_brackets(ci);
    }
}

// ===================================
// DQS
// ===================================
void GowinPacker::pack_dqs(void)
{
    log_info("Pack DQS cells...\n");

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_DQS)
            continue;

        gwu.remove_brackets(ci);
        std::string dqs_mode = ci->params.count(id_DQS_MODE) ? ci->params.at(id_DQS_MODE).as_string() : "X1";
        if (dqs_mode != "X1" && dqs_mode != "X2_DDR2" && dqs_mode != "X2_DDR3" && dqs_mode != "X4" &&
            dqs_mode != "X2_DDR3_EXT") {
            log_error("DQS %s has unsupported DQS_MODE '%s'.\n", ctx->nameOf(ci), dqs_mode.c_str());
        }
        NetInfo *dqs_in = ci->getPort(id_DQSIN);
        if (dqs_in == nullptr || dqs_in->driver.cell == nullptr || dqs_in->driver.port != id_O ||
            !dqs_in->driver.cell->type.in(id_IBUF, id_IOBUF)) {
            log_error("DQSIN of %s must be driven by an input I/O buffer.\n", ctx->nameOf(ci));
        }

        CellInfo *iob = dqs_in->driver.cell;
        if (iob->bel == BelId()) {
            log_error("DQSIN input buffer %s is not placed.\n", ctx->nameOf(iob));
        }
        Loc io_loc = ctx->getBelLocation(iob->bel);
        if (io_loc.z != BelZ::IOBB_Z) {
            log_error("DQSIN input buffer %s must use the B side of its differential I/O pair.\n", ctx->nameOf(iob));
        }
        BelId dqs_bel = ctx->getBelByLocation(Loc(io_loc.x, io_loc.y, BelZ::DQS_Z));
        if (dqs_bel == BelId() || ctx->getBelType(dqs_bel) != id_DQS) {
            log_error("Input buffer %s at %s is not associated with a characterized DQS resource.\n",
                      ctx->nameOf(iob), ctx->nameOfBel(iob->bel));
        }

        if (ci->attrs.count(id_BEL)) {
            BelId requested = ctx->getBelByNameStr(ci->attrs.at(id_BEL).as_string());
            if (requested == BelId() || requested != dqs_bel) {
                log_error("DQS %s is constrained to %s but DQSIN requires %s.\n", ctx->nameOf(ci),
                          ci->attrs.at(id_BEL).as_string().c_str(), ctx->nameOfBel(dqs_bel));
            }
            ci->unsetAttr(id_BEL);
        }
        if (!ctx->checkBelAvail(dqs_bel)) {
            log_error("DQS resource %s required by %s is already occupied by %s.\n", ctx->nameOfBel(dqs_bel),
                      ctx->nameOf(ci), ctx->nameOf(ctx->getBoundBelCell(dqs_bel)));
        }
        ctx->bindBel(dqs_bel, ci, PlaceStrength::STRENGTH_LOCKED);
        log_info("  bound %s to %s from input buffer %s at %s\n", ctx->nameOf(ci), ctx->nameOfBel(dqs_bel),
                 ctx->nameOf(iob), ctx->nameOfBel(iob->bel));
    }
}

// ===================================
// DLL
// ===================================
void GowinPacker::pack_dll(void)
{
    log_info("Pack DLL cells...\n");

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_DLL)
            continue;

        gwu.remove_brackets(ci);
        for (IdString parameter : {id_DLL_FORCE, id_DIV_SEL}) {
            if (!ci->params.count(parameter))
                continue;
            const Property &value = ci->params.at(parameter);
            if (value.is_string || (value.as_int64() != 0 && value.as_int64() != 1)) {
                log_error("DLL %s has unsupported %s value '%s'.\n", ctx->nameOf(ci), parameter.c_str(ctx),
                          value.to_string().c_str());
            }
        }
        std::string codescal = ci->params.count(id_CODESCAL) ? ci->params.at(id_CODESCAL).as_string() : "000";
        if (codescal.size() != 3 || codescal.find_first_not_of("01") != std::string::npos) {
            log_error("DLL %s has unsupported CODESCAL '%s'.\n", ctx->nameOf(ci), codescal.c_str());
        }
        std::string scal_en = ci->params.count(id_SCAL_EN) ? ci->params.at(id_SCAL_EN).as_string() : "true";
        if (scal_en != "true" && scal_en != "false") {
            log_error("DLL %s has unsupported SCAL_EN '%s'.\n", ctx->nameOf(ci), scal_en.c_str());
        }
    }

    // A DQS consumer selects its characterized DLL through the fixed STEP node.
    for (auto &cell : ctx->cells) {
        CellInfo *dqs = cell.second.get();
        if (dqs->type != id_DQS)
            continue;

        CellInfo *dll = nullptr;
        BelId required_bel;
        for (int index = 0; index < 8; ++index) {
            IdString dqs_pin = ctx->idf("DLLSTEP%d", index);
            IdString step_pin = ctx->idf("STEP%d", index);
            NetInfo *step_net = dqs->getPort(dqs_pin);
            if (step_net == nullptr || step_net->driver.cell == nullptr || step_net->driver.cell->type != id_DLL ||
                step_net->driver.port != step_pin) {
                log_error("%s of DQS %s must be driven by matching %s of one DLL.\n", dqs_pin.c_str(ctx),
                          ctx->nameOf(dqs), step_pin.c_str(ctx));
            }
            if (dll == nullptr)
                dll = step_net->driver.cell;
            else if (dll != step_net->driver.cell)
                log_error("All DLLSTEP bits of DQS %s must be driven by one DLL.\n", ctx->nameOf(dqs));

            WireId dqs_wire = ctx->getBelPinWire(dqs->bel, dqs_pin);
            BelId bit_bel;
            for (BelId candidate : ctx->getBels()) {
                if (ctx->getBelType(candidate) != id_DLL)
                    continue;
                if (ctx->getBelPinWire(candidate, step_pin) != dqs_wire)
                    continue;
                if (bit_bel != BelId())
                    log_error("DQS %s has ambiguous DLL association for %s.\n", ctx->nameOf(dqs), dqs_pin.c_str(ctx));
                bit_bel = candidate;
            }
            if (bit_bel == BelId()) {
                log_error("DQS %s has no characterized DLL association for %s.\n", ctx->nameOf(dqs),
                          dqs_pin.c_str(ctx));
            }
            if (required_bel == BelId())
                required_bel = bit_bel;
            else if (required_bel != bit_bel)
                log_error("DQS %s DLLSTEP bits do not resolve to one DLL BEL.\n", ctx->nameOf(dqs));
        }

        if (dll->attrs.count(id_BEL)) {
            BelId requested = ctx->getBelByNameStr(dll->attrs.at(id_BEL).as_string());
            if (requested == BelId() || requested != required_bel) {
                log_error("DLL %s is constrained to %s but DQS %s requires %s.\n", ctx->nameOf(dll),
                          dll->attrs.at(id_BEL).as_string().c_str(), ctx->nameOf(dqs),
                          ctx->nameOfBel(required_bel));
            }
            dll->unsetAttr(id_BEL);
        }
        if (dll->bel != BelId() && dll->bel != required_bel) {
            log_error("DLL %s is already bound to %s but DQS %s requires %s.\n", ctx->nameOf(dll),
                      ctx->nameOfBel(dll->bel), ctx->nameOf(dqs), ctx->nameOfBel(required_bel));
        }
        if (dll->bel == BelId()) {
            if (!ctx->checkBelAvail(required_bel)) {
                log_error("DLL resource %s required by %s is occupied by %s.\n", ctx->nameOfBel(required_bel),
                          ctx->nameOf(dqs), ctx->nameOf(ctx->getBoundBelCell(required_bel)));
            }
            ctx->bindBel(required_bel, dll, PlaceStrength::STRENGTH_LOCKED);
            log_info("  bound %s to %s from DQS %s\n", ctx->nameOf(dll), ctx->nameOfBel(required_bel),
                     ctx->nameOf(dqs));
        }
    }

    // One standalone DLL reproducibly uses the canonical top-left resource.
    for (auto &cell : ctx->cells) {
        CellInfo *dll = cell.second.get();
        if (dll->type != id_DLL || dll->bel != BelId())
            continue;
        BelId requested;
        if (dll->attrs.count(id_BEL)) {
            requested = ctx->getBelByNameStr(dll->attrs.at(id_BEL).as_string());
            if (requested == BelId() || ctx->getBelType(requested) != id_DLL) {
                log_error("DLL %s has invalid BEL constraint '%s'.\n", ctx->nameOf(dll),
                          dll->attrs.at(id_BEL).as_string().c_str());
            }
            dll->unsetAttr(id_BEL);
        } else {
            requested = ctx->getBelByNameStr("X0Y0/DLL");
        }
        if (requested == BelId() || !ctx->checkBelAvail(requested)) {
            log_error("Canonical DLL resource for standalone %s is unavailable.\n", ctx->nameOf(dll));
        }
        ctx->bindBel(requested, dll, PlaceStrength::STRENGTH_LOCKED);
        log_info("  bound standalone %s to %s\n", ctx->nameOf(dll), ctx->nameOfBel(requested));
    }
}

// =========================================
// Create entry points to the clock system
// =========================================
void GowinPacker::pack_buffered_nets(void)
{
    log_info("Pack buffered nets...\n");

    for (auto &net : ctx->nets) {
        NetInfo *ni = net.second.get();
        if (ni->driver.cell == nullptr || ni->users.empty() || net.first == ctx->id("$PACKER_GND") ||
            net.first == ctx->id("$PACKER_VCC")) {
            continue;
        }
        if (ni->attrs.count(id_CLOCK) == 0) {
            if (ctx->settings.count(id_NO_GP_CLOCK_ROUTING)) {
                continue;
            }
            if (gwu.driver_is_clksrc(ni->driver) || (!gwu.driver_is_io(ni->driver))) {
                // no need for buffering
                continue;
            }
            // check users for the clock inputs
            bool has_clock_users = false;
            for (auto usr : ni->users) {
                if (usr.port.in(id_CLKIN, id_CLK, id_CLK0, id_CLK1, id_CLK2, id_CLK3, id_CLKFB)) {
                    has_clock_users = true;
                    break;
                }
            }
            if (!has_clock_users) {
                continue;
            }
            if (ctx->verbose) {
                log_info("Add buffering to a potentially clock network '%s'\n", ctx->nameOf(ni));
            }
        }

        // make new BUF cell single user for the net driver
        IdString buf_name = ctx->idf("%s_BUFG", net.first.c_str(ctx));
        ctx->createCell(buf_name, id_BUFG);
        CellInfo *buf_ci = ctx->cells.at(buf_name).get();
        buf_ci->addInput(id_I);
        // move driver
        CellInfo *driver_cell = ni->driver.cell;
        IdString driver_port = ni->driver.port;

        driver_cell->movePortTo(driver_port, buf_ci, id_O);
        buf_ci->connectPorts(id_I, driver_cell, driver_port);
    }
}

// =========================================
// Create DQCEs
// =========================================
void GowinPacker::pack_dqce(void)
{
    log_info("Pack DQCE cells...\n");

    // At the placement stage, nothing can be said definitively about DQCE,
    // so we make user cells virtual but allocate all available bels by
    // creating and placing cells - we will use some of them after, and
    // delete the rest.
    // We do this here because the decision about which physical DQCEs to
    // use is made during routing, but some of the information (let’s say
    // mapping cell pins -> bel pins) is filled in before routing.
    bool grab_bels = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;
        if (ci.type == id_DQCE) {
            ci.pseudo_cell = std::make_unique<RegionPlug>(Loc(0, 0, 0));
            grab_bels = true;
        }
    }
    if (grab_bels) {
        for (int i = 0; i < 32; ++i) {
            BelId dqce_bel = gwu.get_dqce_bel(ctx->idf("SPINE%d", i));
            if (dqce_bel != BelId()) {
                IdString dqce_name = ctx->idf("$PACKER_DQCE_SPINE%d", i);
                CellInfo *dqce = ctx->createCell(dqce_name, id_DQCE);
                dqce->addInput(id_CE);
                ctx->bindBel(dqce_bel, dqce, STRENGTH_LOCKED);
            }
        }
    }
}

// =========================================
// Create DCSs
// =========================================
void GowinPacker::pack_dcs(void)
{
    log_info("Pack DCS cells...\n");

    // At the placement stage, nothing can be said definitively about DCS,
    // so we make user cells virtual but allocate all available bels by
    // creating and placing cells - we will use some of them after, and
    // delete the rest.
    // We do this here because the decision about which physical DCEs to
    // use is made during routing, but some of the information (let’s say
    // mapping cell pins -> bel pins) is filled in before routing.
    bool grab_bels = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;
        if (ci.type == id_DCS) {
            ci.pseudo_cell = std::make_unique<RegionPlug>(Loc(0, 0, 0));
            grab_bels = true;
        }
    }
    if (grab_bels) {
        for (int i = 0; i < 8; ++i) {
            BelId dcs_bel = gwu.get_dcs_bel(ctx->idf("P%d%dA", 1 + (i % 4), 6 + (i >> 2)));
            if (dcs_bel != BelId()) {
                IdString dcs_name = ctx->idf("$PACKER_DCS_SPINE%d", 8 * (i % 4) + 6 + (i >> 2));
                CellInfo *dcs = ctx->createCell(dcs_name, id_DCS);
                ctx->copyBelPorts(dcs_name, dcs_bel);
                ctx->bindBel(dcs_bel, dcs, STRENGTH_LOCKED);
            }
        }
    }
}

// =========================================
// Create DHCENs
// =========================================
void GowinPacker::pack_dhcens(void)
{
    // Allocate all available dhcen bels; we will find out which of them
    // will actually be used during the routing process.
    bool grab_bels = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;
        if (ci.type == id_DHCEN) {
            ci.pseudo_cell = std::make_unique<RegionPlug>(Loc(0, 0, 0));
            grab_bels = true;
        }
    }
    if (grab_bels) {
        // sane message if new primitives are used with old bases
        auto buckets = ctx->getBelBuckets();
        NPNR_ASSERT_MSG(std::find(buckets.begin(), buckets.end(), id_DHCEN) != buckets.end(),
                        "There are no DHCEN bels to use.");
        int i = 0;
        for (auto &bel : ctx->getBelsInBucket(ctx->getBelBucketForCellType(id_DHCEN))) {
            IdString dhcen_name = ctx->idf("$PACKER_DHCEN_%d", ++i);
            CellInfo *dhcen = ctx->createCell(dhcen_name, id_DHCEN);
            dhcen->addInput(id_CE);
            ctx->bindBel(bel, dhcen, STRENGTH_LOCKED);
        }
    }
}

// =========================================
// Enable UserFlash
// =========================================
void GowinPacker::pack_userflash(bool have_emcu)
{
    log_info("Pack UserFlash cells...\n");
    std::vector<std::unique_ptr<CellInfo>> new_cells;

    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;
        if (!is_userflash(&ci)) {
            continue;
        }

        if (ci.type.in(id_FLASH96K, id_FLASH256K, id_FLASH608K)) {
            // enable
            ci.addInput(id_INUSEN);
            ci.connectPort(id_INUSEN, ctx->nets.at(ctx->id("$PACKER_GND")).get());
        }
        gwu.remove_brackets(&ci);

        if (have_emcu) {
            continue;
        }

        // add invertor
        int lut_idx = 0;
        auto add_inv = [&](IdString port, PortType port_type) {
            if (!gwu.port_used(&ci, port)) {
                return;
            }

            std::unique_ptr<CellInfo> lut_cell =
                    gwu.create_cell(gwu.create_aux_name(ci.name, lut_idx, "_lut$"), id_LUT4);
            new_cells.push_back(std::move(lut_cell));
            CellInfo *lut = new_cells.back().get();
            lut->addInput(id_I0);
            lut->addOutput(id_F);
            lut->setParam(id_INIT, 0x5555);
            ++lut_idx;

            if (port_type == PORT_IN) {
                ci.movePortTo(port, lut, id_I0);
                lut->connectPorts(id_F, &ci, port);
            } else {
                ci.movePortTo(port, lut, id_F);
                ci.connectPorts(port, lut, id_I0);
            }
        };
        for (auto pin : ci.ports) {
            if (pin.second.type == PORT_OUT) {
                add_inv(pin.first, PORT_OUT);
            } else {
                if (pin.first == id_INUSEN) {
                    continue;
                }
                if (ci.type == id_FLASH608K && pin.first.in(id_XADR0, id_XADR1, id_XADR2, id_XADR3, id_XADR4, id_XADR5,
                                                            id_XADR6, id_XADR7, id_XADR8)) {
                    continue;
                }
                add_inv(pin.first, PORT_IN);
            }
        }
    }
    for (auto &ncell : new_cells) {
        ctx->cells[ncell->name] = std::move(ncell);
    }
}

// =========================================
// Create EMCU
// =========================================
void GowinPacker::pack_emcu_and_flash(void)
{
    log_info("Pack EMCU and UserFlash cells...\n");
    std::vector<std::unique_ptr<CellInfo>> new_cells;

    bool have_emcu = false;
    for (auto &cell : ctx->cells) {
        auto &ci = *cell.second;
        if (!is_emcu(&ci)) {
            continue;
        }
        have_emcu = true;

        gwu.remove_brackets(&ci);

        // The flash data bus is connected directly to the CPU so just disconnect these networks
        // also other non-switched networks
        ci.disconnectPort(ctx->id("DAPNTDOEN"));
        ci.disconnectPort(ctx->id("DAPNTRST"));
        ci.disconnectPort(ctx->id("DAPTDO"));
        ci.disconnectPort(ctx->id("DAPTDI"));
        ci.disconnectPort(ctx->id("TARGFLASH0HREADYMUX"));
        ci.disconnectPort(ctx->id("TARGEXP0HAUSER"));
        ci.disconnectPort(ctx->id("TARGFLASH0EXRESP"));
        ci.disconnectPort(ctx->id("PORESETN"));
        ci.disconnectPort(ctx->id("SYSRESETN"));
        ci.disconnectPort(ctx->id("DAPSWDITMS"));
        ci.disconnectPort(ctx->id("DAPSWCLKTCK"));
        ci.disconnectPort(ctx->id("TPIUTRACECLK"));
        for (int i = 0; i < 32; ++i) {
            if (i < 4) {
                if (i < 3) {
                    ci.disconnectPort(ctx->idf("TARGFLASH0HSIZE%d", i));
                    ci.disconnectPort(ctx->idf("TARGFLASH0HBURST%d", i));
                    ci.disconnectPort(ctx->idf("TARGFLASH0HRUSER%d", i));
                    ci.disconnectPort(ctx->idf("INITEXP0HRUSER%d", i));
                }
                // ci.disconnectPort(ctx->idf("TARGFLASH0HPROT%d", i));
                ci.disconnectPort(ctx->idf("TARGEXP0HWUSER%d", i));
                ci.disconnectPort(ctx->idf("MTXREMAP%d", i));
            }
            // ins
            ci.disconnectPort(ctx->idf("TARGFLASH0HRDATA%d", i));
        }
    }
    pack_userflash(have_emcu);
}

void GowinPacker::run(void)
{
    handle_constants();
    pack_iobs();
    ctx->check();

    pack_i3c();
    ctx->check();

    pack_mipi();
    ctx->check();

    pack_diff_iobs();
    ctx->check();

    pack_dqs();
    ctx->check();

    pack_dll();
    ctx->check();

    pack_io_regs();
    ctx->check();

    pack_iodelay();
    ctx->check();

    pack_iem();
    ctx->check();

    pack_iologic();
    ctx->check();

    pack_io16();
    ctx->check();

    pack_gsr();
    ctx->check();

    pack_pincfg();
    ctx->check();

    pack_hclk();
    ctx->check();

    pack_dlldly();
    ctx->check();

    pack_bandgap();
    ctx->check();

    pack_wideluts();
    ctx->check();

    pack_alus();
    ctx->check();

    pack_ssram();
    ctx->check();

    constrain_lutffs();
    ctx->check();

    pack_pll();
    ctx->check();

    pack_adc();
    ctx->check();

    pack_bsram();
    ctx->check();

    pack_dsp();
    ctx->check();

    pack_inv();
    ctx->check();

    pack_buffered_nets();
    ctx->check();

    pack_emcu_and_flash();
    ctx->check();

    pack_dhcens();
    ctx->check();

    pack_dqce();
    ctx->check();

    pack_dcs();
    ctx->check();

    ctx->fixupHierarchy();
    ctx->check();
}

void gowin_pack(Context *ctx)
{
    GowinPacker packer(ctx);
    packer.run();
}

NEXTPNR_NAMESPACE_END
