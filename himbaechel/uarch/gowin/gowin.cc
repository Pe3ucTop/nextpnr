#include <algorithm>
#include <map>

#include "himbaechel_api.h"
#include "himbaechel_helpers.h"
#include "log.h"
#include "nextpnr.h"

#define GEN_INIT_CONSTIDS
#define HIMBAECHEL_CONSTIDS "uarch/gowin/constids.inc"
#include "himbaechel_constids.h"

#include "array2d.h"
#include "command.h"
#include "cst.h"
#include "globals.h"
#include "gowin.h"
#include "gowin_utils.h"
#include "pack.h"

#include "placer_heap.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {
struct GowinImpl : HimbaechelAPI
{

    ~GowinImpl() {};
    po::options_description getUArchOptions() override;
    void init_database(Arch *arch) override;
    void init(Context *ctx) override;

    void pack() override;
    void prePlace() override;
    void postPlace() override;
    void preRoute() override;
    void postRoute() override;

    bool isBelLocationValid(BelId bel, bool explain_invalid) const override;
    void notifyBelChange(BelId bel, CellInfo *cell) override;

    delay_t estimateDelay(WireId src, WireId dst) const override;

    // Bel bucket functions
    IdString getBelBucketForCellType(IdString cell_type) const override;

    bool isValidBelForCellType(IdString cell_type, BelId bel) const override;

    // wires
    bool checkPipAvail(PipId pip) const override;
    bool checkPipAvailForNet(PipId pip, const NetInfo *net) const override;

    // Cluster
    bool isClusterStrict(const CellInfo *cell) const override { return true; }
    bool getClusterPlacement(ClusterId cluster, BelId root_bel,
                             std::vector<std::pair<CellInfo *, BelId>> &placement) const override;

    void configurePlacerHeap(PlacerHeapCfg &cfg) override;

    void drawBel(std::vector<GraphicElement> &g, GraphicElement::style_t style, IdString bel_type, Loc loc) override;

  private:
    HimbaechelHelpers h;
    GowinUtils gwu;

    IdString chip;
    IdString partno;

    std::set<BelId> inactive_bels;

    // Validity checking
    struct GowinCellInfo
    {
        // slice info
        const NetInfo *lut_f = nullptr;
        const NetInfo *ff_d = nullptr, *ff_ce = nullptr, *ff_clk = nullptr, *ff_lsr = nullptr;
        const NetInfo *alu_sum = nullptr;
        // dsp info
        const NetInfo *dsp_asign = nullptr, *dsp_bsign = nullptr, *dsp_asel = nullptr, *dsp_bsel = nullptr,
                      *dsp_ce = nullptr, *dsp_clk = nullptr, *dsp_reset = nullptr;
        const NetInfo *dsp_5a_clk0 = nullptr, *dsp_5a_clk1 = nullptr, *dsp_5a_ce0 = nullptr, *dsp_5a_ce1 = nullptr,
                      *dsp_5a_reset0 = nullptr, *dsp_5a_reset1 = nullptr;
        bool dsp_soa_reg;
        bool dsp_soreg;
    };
    std::vector<GowinCellInfo> fast_cell_info;
    void assign_cell_info();

    // If there is an unused LUT adjacent to FF, use it
    void create_passthrough_luts(void);

    // Remember HCLK sections that have been reserved to route HCLK signals
    std::set<BelId> routing_reserved_hclk_sections;

    // dsp control nets
    // Each DSP and each macro has a small set of control wires that are
    // allocated to internal primitives as needed. It is assumed that most
    // primitives use the same signals for CE, CLK and especially RESET, so
    // these wires are few and need to be controlled.
    struct dsp_info
    {
        dict<IdString, int> ce;    // CE nets counter
        dict<IdString, int> clk;   // CLK nets counter
        dict<IdString, int> reset; // RESET nets counter
        int mode9bit;              // 9 bit elements counter
        int mode18bit;             // 18 bit elements counter
    };
    dict<BelId, dsp_info> dsp_info;
    dict<BelId, CellInfo *> dsp_bel2cell; // Remember the connection with cells
                                          // since this information is already lost during unbinding
    void adjust_dsp_pin_mapping(void);

    // Place explicityl constrained or implicitly constrained (by IOLOGIC) CLKDIV and CLKDIV2 cells
    // to avoid routing conflicts and maximize utilization
    void place_constrained_hclk_cells();

    // Deterministic placement of the DSP chains (see prepack_dsp_chains())
    void prepack_dsp_chains();

    // Log: DSP chains before placement (and whether they can fit the DSP rows at all), DSP rows after placement
    void report_dsp_chains() const;
    void report_dsp_rows() const;
    // DSP cell or chain (cluster root): number of 18-bit halves (slots) of DSP macros it occupies, DUMMY cells included
    int dsp_cluster_halves(const CellInfo *ci) const;
    void place_5a_hclks(void);

    // bel placement validation
    bool slice_valid(int x, int y, int z) const;
    bool dsp_valid(Loc l, IdString bel_type, bool explain_invalid) const;
    // DSP_ROW attribute: restrict a DSP cell / DSP chain to one DSP row (0 = first row in the order of the tile Y)
    std::vector<int> dsp_rows; // sorted Y of the DSP rows of the device
    bool dsp_row_ok(const CellInfo *ci, int y) const;
    bool hclk_valid(BelId bel, IdString bel_type) const;

    array2d<std::vector<CellInfo *>> fast_logic_cell;

    delay_t delay_m, delay_c;
};

struct GowinArch : HimbaechelArch
{
    GowinArch() : HimbaechelArch("gowin") {};

    bool match_device(const std::string &device) override { return device.size() > 2 && device.substr(0, 2) == "GW"; }

    std::unique_ptr<HimbaechelAPI> create(const std::string &device) override { return std::make_unique<GowinImpl>(); }
} gowinArch;

po::options_description GowinImpl::getUArchOptions()
{
    po::options_description specific("Gowin specific options");
    specific.add_options()("family", po::value<std::string>(), "GOWIN chip family");
    specific.add_options()("cst", po::value<std::string>(), "name of constraints file");
    specific.add_options()("ireg_in_iob", "place input registers in IOB");
    specific.add_options()("oreg_in_iob", "place output registers in IOB");
    specific.add_options()("ioreg_in_iob", "place I/O registers in IOB");
    specific.add_options()("disable_gp_clock_routing", "disable clock network routing from GP pins");
    specific.add_options()("sspi_as_gpio", "use SSPI pins as GPIO");
    specific.add_options()("i2c_as_gpio", "use I2C pins as GPIO");
    specific.add_options()("dsp-prepack", po::value<std::string>(),
                           "place the DSP chains before the placer: auto (default, only if the DSP macros are nearly "
                           "full), on, off");
    return specific;
}

void GowinImpl::init_database(Arch *arch)
{
    init_uarch_constids(arch);
    const ArchArgs &args = arch->args;
    // --vopt family=<family> is a compatibility way of setting --chipdb
    if (args.options.count("family")) {
        if (!args.chipdb_override.empty())
            log_error("Use either --chipdb or --vopt family, not both.\n");
        arch->args.chipdb_override =
                proc_share_dirname() + "himbaechel/gowin/chipdb-" + args.options["family"].as<std::string>() + ".bin";
    }
    arch->load_partnumber("Specify the family with --vopt family=<family>.");
    std::string family = arch->chip_info->name.get();

    // These fields go in the header of the output JSON file and can help
    // gowin_pack support different architectures
    arch->settings[arch->id("packer.arch")] = std::string("himbaechel/gowin");
    arch->settings[arch->id("packer.chipdb")] = family;

    chip = arch->id(family);
    std::string pn = args.device;
    partno = arch->id(pn);
    arch->settings[arch->id("packer.partno")] = pn;
}

void GowinImpl::init(Context *ctx)
{
    h.init(ctx);
    HimbaechelAPI::init(ctx);

    gwu.init(ctx);

    const ArchArgs &args = ctx->args;

    // package and speed class are selected by the partnumber
    if (ctx->package_info == nullptr) {
        log_error("No package for partnumber %s\n", partno.c_str(ctx));
    }

    // constraints
    if (args.options.count("cst")) {
        ctx->settings[ctx->id("cst.filename")] = args.options["cst"].as<std::string>();
    }

    // place registers in IO blocks
    if (args.options.count("ireg_in_iob")) {
        ctx->settings[id_IREG_IN_IOB] = Property(1);
    }
    if (args.options.count("oreg_in_iob")) {
        ctx->settings[id_OREG_IN_IOB] = Property(1);
    }
    if (args.options.count("ioreg_in_iob")) {
        ctx->settings[id_IOREG_IN_IOB] = Property(1);
    }

    // smart clock routing
    if (args.options.count("disable_gp_clock_routing")) {
        ctx->settings[id_NO_GP_CLOCK_ROUTING] = Property(1);
    }

    // configure delay estimates for A*
    if (args.device.rfind("GW2A", 0) == 0 || args.device.rfind("GW5A", 0) == 0) {
        delay_c = 300;
        delay_m = 60;
        ctx->ripup_penalty = 400;
    } else {
        delay_c = 600;
        delay_m = 120;
        ctx->ripup_penalty = 800;
    }
}

// We do not allow the use of global wires that bypass a special router.
bool GowinImpl::checkPipAvail(PipId pip) const
{
    return (ctx->getWireConstantValue(ctx->getPipSrcWire(pip)) != IdString()) ||
           (!(gwu.is_global_pip(pip) || gwu.is_segment_pip(pip)));
}

bool GowinImpl::checkPipAvailForNet(PipId pip, const NetInfo *net) const
{
    return (net->constant_value == IdString() && ctx->getWireConstantValue(ctx->getPipSrcWire(pip)) != IdString()) ||
           (!(gwu.is_global_pip(pip) || gwu.is_segment_pip(pip)));
}

void GowinImpl::pack()
{
    if (ctx->settings.count(ctx->id("cst.filename"))) {
        std::string filename = ctx->settings[ctx->id("cst.filename")].as_string();
        auto in = open_ifstream_and_log_error(filename, "CST file");

        if (!gowin_apply_constraints(ctx, in)) {
            log_error("failed to parse CST file '%s'\n", filename.c_str());
        }
    }
    gowin_pack(ctx);
}

// One DSP macro, in a rough approximation, consists of 5 large operating
// blocks (pre-adders, multipliers and alu), at almost every input (blocks
// usually have two of them) you can turn on registers, in addition, there are
// registers on a dedicated operand shift line between DSP and registers at
// the outputs. As we see, the number of registers is large, but the DSP has
// only four inputs for each of the CE, CLK and RESET signals, and here we tell
// gowin_pack which version of each signal is used by which block.
// We also indicate to the router which Bel's pin to use.
void GowinImpl::adjust_dsp_pin_mapping(void)
{
    if (gwu.has_5A_DSP()) {
        return;
    }
    // The Gowin IDE routes RESET to RSTIN1 for every register of a
    // MULTALU18X18 with ACCLOAD_REG set and leaves the ALUSEL register on the
    // unused RSTIN0, so RESET never clears ALUSEL.  Emulate this: in a DSP
    // that holds such a cell all RESET nets are shifted by one pin (if there
    // is room), the packer then keeps ALUSEL on RSTIN0.
    // (the same holds for MULTADDALU18X18: its ALUSEL registers are not reset by RESET in the vendor model)
    auto accload_param = [&](CellInfo *c, const char *name) {
        return c->params.count(ctx->id(name)) && c->params.at(ctx->id(name)).as_int64() != 0;
    };
    pool<BelId> reset_shift_dsps;
    for (auto b2c : dsp_bel2cell) {
        CellInfo *ci = b2c.second;
        if (ci->type != id_MULTALU18X18 && ci->type != id_MULTADDALU18X18) {
            continue;
        }
        if (!accload_param(ci, "ACCLOAD_REG0") && !accload_param(ci, "ACCLOAD_REG1")) {
            continue;
        }
        Loc loc = ctx->getBelLocation(b2c.first);
        BelId dsp = ctx->getBelByLocation(Loc(loc.x, loc.y, BelZ::DSP_Z));
        if (dsp_info.at(dsp).reset.size() < 4) {
            reset_shift_dsps.insert(dsp);
        }
    }
    for (auto b2c : dsp_bel2cell) {
        BelId bel = b2c.first;
        Loc loc = ctx->getBelLocation(bel);
        CellInfo *ci = b2c.second;
        const auto dsp_data = fast_cell_info.at(ci->flat_index);

        auto set_cell_bel_pin = [&](dict<IdString, int> nets, IdString pin, IdString net_name, const char *fmt,
                                    const char *fmt_double = nullptr, int shift = 0) {
            int i = shift;
            for (auto net_cnt : nets) {
                if (net_cnt.first == net_name) {
                    break;
                }
                ++i;
            }
            ci->cell_bel_pins.at(pin).clear();
            if (fmt_double == nullptr) {
                ci->cell_bel_pins.at(pin).push_back(ctx->idf(fmt, i));
            } else {
                ci->cell_bel_pins.at(pin).push_back(ctx->idf(fmt_double, i, 0));
                ci->cell_bel_pins.at(pin).push_back(ctx->idf(fmt_double, i, 1));
            }
            ci->setAttr(pin, i);
        };

        if (dsp_data.dsp_reset != nullptr) {
            BelId dsp = ctx->getBelByLocation(Loc(loc.x, loc.y, BelZ::DSP_Z));
            if (reset_shift_dsps.count(dsp) && (ci->type == id_MULTALU18X18 || ci->type == id_MULTADDALU18X18) &&
                (accload_param(ci, "ACCLOAD_REG0") || accload_param(ci, "ACCLOAD_REG1"))) {
                // tell the packer that the ALUSEL registers sit on the (GND tied) RSTIN0
                ci->setAttr(ctx->id("ALUSEL_RSTIN0"), 1);
                // Tie the unused RSTIN0 (ALUSEL reset) to GND, otherwise the
                // floating pin keeps ALUSEL in reset.
                IdString gnd_port = ctx->id("RESET_ALUSEL");
                if (!ci->ports.count(gnd_port)) {
                    ci->addInput(gnd_port);
                }
                ci->connectPort(gnd_port, ctx->nets.at(ctx->id("$PACKER_GND")).get());
                ci->cell_bel_pins[gnd_port].clear();
                ci->cell_bel_pins[gnd_port].push_back(ctx->id("RESET0"));
            }
            set_cell_bel_pin(dsp_info.at(dsp).reset, id_RESET, dsp_data.dsp_reset->name, "RESET%d",
                             ci->type == id_MULT36X36 ? "RESET%d%d" : nullptr, reset_shift_dsps.count(dsp) ? 1 : 0);
        }
        if (dsp_data.dsp_ce != nullptr) {
            BelId dsp = ctx->getBelByLocation(Loc(loc.x, loc.y, gwu.get_dsp_macro(loc.z)));
            set_cell_bel_pin(dsp_info.at(dsp).ce, id_CE, dsp_data.dsp_ce->name, "CE%d",
                             ci->type == id_MULT36X36 ? "CE%d%d" : nullptr);
        }
        if (dsp_data.dsp_clk != nullptr) {
            BelId dsp = ctx->getBelByLocation(Loc(loc.x, loc.y, gwu.get_dsp_macro(loc.z)));
            set_cell_bel_pin(dsp_info.at(dsp).clk, id_CLK, dsp_data.dsp_clk->name, "CLK%d",
                             ci->type == id_MULT36X36 ? "CLK%d%d" : nullptr);
        }
    }
}

// GW5A HCLK
// Each serializer/deserializer can use one of several HCLK wire from a block
// (hclk_idx), but only from the specific block assigned to that
// serializer/deserializer.
// Each HCLK line can be routed through a CLKDIV2 primitive, which halves the signal frequency.
//
// Thus, if the SERDES uses CLKDIV2, the latter must be placed in the specific
// HCLK block corresponding to the SERDES (since the SERDES is part of the I/O,
// and we do not allow unconstrained I/O, the placement of the SERDES is always
// known).
//
// Since users typically do not track which pins belong to which HCLK block,
// situations may arise where a single CLKDIV2 divider in the design serves as
// the signal source for SERDES located in different HCLK blocks, making it
// impossible to connect them. Alternatively, some SERDES in one block may
// receive the signal directly, while others receive it from the CLKDIV2.
//
// Here, we solve this by duplicating the CLKDIV2 cells and placing them
// exactly where they serve specific HCLK blocks.
//
// Information regarding which IO corresponds to a specific HCLK, as well as
// the placement of CLKDIV2 for that specific HCLK, is retrieved from the
// chip's database.
//
// CLKDIV can be used either on its own or in conjunction with CLKDIV2;
// however, in the latter case, there is only one CLKDIV2->CLKDIV connection,
// and it is non-switchable. This makes it necessary to clone CLKDIV2 when
// using it with multiple CLKDIVs.
//
void GowinImpl::place_5a_hclks(void)
{
    std::vector<std::unique_ptr<CellInfo>> new_cells;
    // Cloned CLKDIV2 cells
    dict<int, CellInfo *> clkdiv2_clones;
    // CLKDIV cells
    std::vector<CellInfo *> clkdiv_list;
    // Which users need to be reconnected, and to where.
    std::vector<std::pair<PortRef, CellInfo *>> users_to_reconect;
    // CLKDIV2 allocator
    dict<int, std::vector<Loc>> free_clkdiv2;

    // SERDES can use any wire from the HCLK block; here, we select a wire from
    // the unused ones and return the CLKDIV2 location that serves that wire.
    auto alloc_clkdiv2 = [&](int hclk_idx, CellInfo *ci) -> Loc {
        // first allocation for hclk_idx
        if (!free_clkdiv2.count(hclk_idx)) {
            std::vector<Loc> locs;
            gwu.get_clkdiv2_locs(hclk_idx, locs);
            free_clkdiv2[hclk_idx] = locs;
        }

        if (!free_clkdiv2.at(hclk_idx).size()) {
            log_error("Can't place %s CLKDIV2.\n", ctx->nameOf(ci));
        }
        Loc loc = free_clkdiv2.at(hclk_idx).back();
        free_clkdiv2.at(hclk_idx).pop_back();
        return loc;
    };

    // If CLKDIV is used together with CLKDIV2, we should place them together.
    auto make_clkdiv2_clkdiv_cluster = [&](CellInfo *ci, CellInfo *clkdiv) -> void {
        if (ctx->debug) {
            log_info("  Make cluster from %s and %s.\n", ctx->nameOf(ci), ctx->nameOf(clkdiv));
        }

        ci->cluster = ci->name;
        ci->constr_abs_z = false;
        ci->constr_children.push_back(clkdiv);

        clkdiv->cluster = ci->name;
        clkdiv->constr_abs_z = false;
        clkdiv->constr_x = 0;
        clkdiv->constr_y = 0;
        clkdiv->constr_z = BelZ::CLKDIV_0_Z - BelZ::CLKDIV2_0_Z;
    };

    for (auto &cell : ctx->cells) {
        auto ci = cell.second.get();

        // The CLKDIV2s described in the design
        if (is_clkdiv2(ci)) {
            NetInfo *hclk_net = ci->getPort(id_CLKOUT);
            if (!hclk_net || !ci->getPort(id_HCLKIN)) {
                continue;
            }
            if (ctx->debug) {
                log_info("  CLKDIV2 cell:%s, HCLKIN:%s, CLKOUT:%s\n", ctx->nameOf(ci),
                         ctx->nameOf(ci->getPort(id_HCLKIN)), ctx->nameOf(hclk_net));
            }

            clkdiv2_clones.clear();
            clkdiv_list.clear();
            users_to_reconect.clear();
            int cur_clkdiv2_hclk_idx = -1;

            // CLKDIV and SERDES only
            for (auto user : hclk_net->users) {
                if (is_clkdiv(user.cell)) {
                    clkdiv_list.push_back(user.cell);
                }
                if (!is_iologico(user.cell) && !is_iologici(user.cell)) {
                    continue;
                }
                // checking users' hclk index
                NPNR_ASSERT(user.cell->bel != BelId());
                Loc user_loc = ctx->getBelLocation(user.cell->bel);
                int hclk_idx = gwu.get_hclk_for_io(user_loc);
                if (hclk_idx == -1) {
                    log_error("%s can't use HCLK with %s.\n", ctx->nameOf(user.cell), ctx->nameOf(ci));
                }

                if (cur_clkdiv2_hclk_idx == -1) {
                    // Place CLKDIV2
                    cur_clkdiv2_hclk_idx = hclk_idx;
                    BelId bel = ctx->getBelByLocation(alloc_clkdiv2(hclk_idx, ci));
                    ctx->bindBel(bel, ci, PlaceStrength::STRENGTH_LOCKED);
                    if (ctx->debug) {
                        log_info("  @%s\n", ctx->nameOfBel(bel));
                    }
                    if (ctx->debug) {
                        log_info("    hclk:%d - %s %s\n", hclk_idx, ctx->nameOfBel(user.cell->bel),
                                 ctx->nameOf(user.cell));
                    }
                    continue;
                }

                // If the SERDES is in the current HCLK block, it remains there
                if (cur_clkdiv2_hclk_idx == hclk_idx) {
                    if (ctx->debug) {
                        log_info("    hclk:%d - %s %s\n", hclk_idx, ctx->nameOfBel(user.cell->bel),
                                 ctx->nameOf(user.cell));
                    }
                    continue;
                }

                // Since the SERDES is located in a different HCLK block, we
                // need to create a copy of CLKDIV2 and save the SERDES
                // for later connection to the copy.
                CellInfo *new_clkdiv2;
                if (clkdiv2_clones.count(hclk_idx)) {
                    // already have clone
                    new_clkdiv2 = clkdiv2_clones.at(hclk_idx);
                } else {
                    // create clone
                    new_cells.push_back(gwu.create_cell(gwu.create_aux_name(ci->name, hclk_idx), id_CLKDIV2));
                    new_clkdiv2 = new_cells.back().get();
                    new_clkdiv2->addInput(id_HCLKIN);
                    new_clkdiv2->addOutput(id_CLKOUT);
                    clkdiv2_clones[hclk_idx] = new_clkdiv2;
                    if (ctx->debug) {
                        log_info("    create clone for hclk:%d - %s\n", hclk_idx, ctx->nameOf(new_clkdiv2));
                    }
                }
                users_to_reconect.push_back(std::make_pair(user, new_clkdiv2));
            }
            // move the SERDES by connecting it to a copy of CLKDIV2
            for (auto us_ci : users_to_reconect) {
                PortRef user = us_ci.first;
                CellInfo *new_clkdiv2 = us_ci.second;
                if (ctx->debug) {
                    log_info("   reconnect %s.%s to %s\n", ctx->nameOf(user.cell), user.port.c_str(ctx),
                             ctx->nameOf(new_clkdiv2));
                }
                // input is same
                if (!new_clkdiv2->getPort(id_HCLKIN)) {
                    ci->copyPortTo(id_HCLKIN, new_clkdiv2, id_HCLKIN);
                }
                // move user
                user.cell->disconnectPort(user.port);
                new_clkdiv2->connectPorts(id_CLKOUT, user.cell, user.port);
            }

            // Place CLKDIV
            if (clkdiv_list.size()) {
                // First, the most common configuration: a single CLKDIV connected to former CLKDIV2
                CellInfo *clkdiv = clkdiv_list.back();
                clkdiv_list.pop_back();

                // Place CLKDIV only if CLKDIV2 is placed
                if (ci->bel != BelId()) {
                    Loc loc = ctx->getBelLocation(ci->bel);
                    loc.z = loc.z - BelZ::CLKDIV2_0_Z + BelZ::CLKDIV_0_Z;
                    BelId bel = ctx->getBelByLocation(loc);
                    ctx->bindBel(bel, clkdiv, PlaceStrength::STRENGTH_LOCKED);
                } else {
                    make_clkdiv2_clkdiv_cluster(ci, clkdiv);
                }

                // Connect the remaining CLKDIVs to the clones
                int name_sfx = 0;
                for (auto clkdiv : clkdiv_list) {
                    CellInfo *clone;
                    // If we have free clones
                    if (clkdiv2_clones.size()) {
                        clone = clkdiv2_clones.begin()->second;
                        clkdiv2_clones.erase(clkdiv2_clones.begin());
                    } else {
                        // create clone
                        ++name_sfx;
                        new_cells.push_back(
                                gwu.create_cell(gwu.create_aux_name(ci->name, name_sfx, "$for_clkdiv"), id_CLKDIV2));
                        clone = new_cells.back().get();
                        clone->addInput(id_HCLKIN);
                        clone->addOutput(id_CLKOUT);
                        // input is same
                        ci->copyPortTo(id_HCLKIN, clone, id_HCLKIN);
                    }
                    clkdiv->disconnectPort(id_HCLKIN);
                    clone->connectPorts(id_CLKOUT, clkdiv, id_HCLKIN);
                }
            }
        }
    }

    // Place new CLKDIV2
    for (auto &ncell : new_cells) {
        CellInfo *ci = ncell.get();
        NetInfo *hclk_net = ci->getPort(id_CLKOUT);
        if (ctx->debug) {
            log_info("  CLKDIV2 cell:%s, HCLKIN:%s, CLKOUT:%s\n", ctx->nameOf(ci), ctx->nameOf(ci->getPort(id_HCLKIN)),
                     ctx->nameOf(hclk_net));
        }

        // If we have only one user, and that user is CLKDIV, then there are no
        // strict restrictions on location; the only requirement is that they
        // be co-located — so we create a cluster.
        if (hclk_net->users.entries() == 1 && is_clkdiv((*hclk_net->users.begin()).cell)) {
            make_clkdiv2_clkdiv_cluster(ci, (*hclk_net->users.begin()).cell);
        } else {
            // Any user can be used to determine hclk_idx because we connected them
            // to copies of CLKDIV2 based precisely on the fact that hclk_idx is
            // the same
            PortRef &user = *hclk_net->users.begin();
            Loc user_loc = ctx->getBelLocation(user.cell->bel);
            int hclk_idx = gwu.get_hclk_for_io(user_loc);

            BelId bel = ctx->getBelByLocation(alloc_clkdiv2(hclk_idx, ci));
            ctx->bindBel(bel, ci, PlaceStrength::STRENGTH_LOCKED);
            if (ctx->debug) {
                log_info("  @%s\n", ctx->nameOfBel(bel));
                log_info("    hclk:%d - %s %s\n", hclk_idx, ctx->nameOfBel(user.cell->bel), ctx->nameOf(user.cell));
            }
            // Place CLKDIV if any
            for (auto user : hclk_net->users) {
                if (is_clkdiv(user.cell)) {
                    Loc loc = ctx->getBelLocation(ci->bel);
                    loc.z = loc.z - BelZ::CLKDIV2_0_Z + BelZ::CLKDIV_0_Z;
                    BelId bel = ctx->getBelByLocation(loc);
                    ctx->bindBel(bel, user.cell, PlaceStrength::STRENGTH_LOCKED);
                }
            }
        }
        ctx->cells[ncell->name] = std::move(ncell);
    }
}

/*
   Each HCLK section can serve one of three purposes:
       1. A simple routing path to IOLOGIC FCLK or PLL inputs
       2. CLKDIV2
       3. CLKDIV (only one section at any time)

   Our task is to distribute HCLK signal providers to sections in a way that maximizes utilization while
   enforcing user constraints on CLKDIV placement. We achieve this by solving two bipartite matchings:
   - The first determines the best HCLK to place a CLKDIV within the established graph. This is then refined
       to determine what section to assign the CLKDIV to based on what IOLOGIC it connects to
   - The second determines which HCLK sections to use as CLKDIV2 or to reserve for routing.
*/
void GowinImpl::place_constrained_hclk_cells()
{
    log_info("Running custom HCLK placer...\n");
    if (gwu.has_5A_HCLK()) {
        place_5a_hclks();
        return;
    }

    std::map<IdStringList, IdString> constrained_clkdivs;
    std::map<BelId, std::set<std::pair<IdString, int>>> bel_cell_map;
    std::vector<std::pair<IdString, int>> alias_cells;
    std::map<std::pair<IdString, int>, BelId> final_placement;

    const bool chip_has_clkdiv_hclk_connection = gwu.has_CLKDIV_HCLK();
    const bool chip_has_pll_hclk = gwu.has_PLL_HCLK();
    pool<BelId> free_pll_bels;
    if (chip_has_pll_hclk) {
        // gather free PLL bels
        for (auto bel : ctx->getBels()) {
            if (ctx->getBelType(bel).in(id_rPLL, id_PLLVR) && !ctx->getBoundBelCell(bel)) {
                free_pll_bels.insert(bel);
            }
        }
    }

    const auto is_hclk_user = [&](const CellInfo *ci) -> bool {
        if ((is_iologici(ci) || is_iologico(ci)) &&
            !ci->type.in(id_ODDR, id_ODDRC, id_IDDR, id_IDDRC, id_IOLOGICI_EMPTY, id_IOLOGICO_EMPTY)) {
            return true;
        }
        if (chip_has_pll_hclk && is_pll(ci)) {
            return true;
        }
        return false;
    };

    // returns the list of networks connected to the cell
    std::vector<const NetInfo *> net_list;
    auto get_nets = [&](const CellInfo *ci) -> void {
        net_list.clear();
        if (is_iologici(ci) || is_iologico(ci)) {
            net_list.push_back(ci->getPort(id_FCLK));
            return;
        }
        if (chip_has_pll_hclk && is_pll(ci)) {
            net_list.push_back(ci->getPort(id_CLKIN));
            net_list.push_back(ci->getPort(id_CLKFB));
            return;
        }
    };

    // cell, port
    std::set<IdString> seen_hclk_users;
    for (auto &cell : ctx->cells) {
        auto ci = cell.second.get();

        if (is_clkdiv(ci) && ci->attrs.count(id_BEL)) {
            BelId constrained_bel = ctx->getBelByName(IdStringList::parse(ctx, ci->attrs.at(id_BEL).as_string()));
            NPNR_ASSERT(constrained_bel != BelId() && ctx->getBelType(constrained_bel) == id_CLKDIV);
            auto hclk_id_loc = gwu.get_hclk_id(constrained_bel);
            constrained_clkdivs[hclk_id_loc] = ci->name;
        }

        if ((seen_hclk_users.find(ci->name) != seen_hclk_users.end()))
            continue;

        if (is_hclk_user(ci)) {
            get_nets(ci);
            for (auto &hclk_net : net_list) {
                if (!hclk_net) {
                    continue;
                }
                CellInfo *hclk_driver = hclk_net->driver.cell;
                if (!hclk_driver)
                    continue;
                if (!(chip_has_clkdiv_hclk_connection || hclk_driver->type == id_CLKDIV2)) {
                    continue;
                }

                int alias_count = 0;
                std::set<std::set<BelId>> seen_options;
                for (auto user : hclk_net->users) {
                    std::vector<BelId> bel_candidates;
                    std::set<BelId> these_options;

                    if (!is_hclk_user(user.cell)) {
                        continue;
                    }
                    seen_hclk_users.insert(user.cell->name);

                    if (ctx->debug) {
                        log_info("Custom HCLK Placer: Found HCLK user: %s\n", user.cell->name.c_str(ctx));
                    }

                    if (is_pll(user.cell) && user.cell->bel == BelId()) {
                        if (free_pll_bels.empty()) {
                            log_error("No BELs for %s\n", ctx->nameOf(user.cell));
                        }
                        ctx->bindBel(free_pll_bels.pop(), user.cell, PlaceStrength::STRENGTH_LOCKED);
                    }

                    gwu.find_connected_bels(user.cell, user.port, id_CLKDIV2, id_CLKOUT, 1000000, bel_candidates);
                    these_options.insert(bel_candidates.begin(), bel_candidates.end());

                    if (seen_options.find(these_options) != seen_options.end())
                        continue;
                    seen_options.insert(these_options);

                    // When an HCLK signal is routed to different (and disconnected) FCLKs, we treat each new
                    // HCLK-FCLK connection as a pseudo-HCLK cell since it must also be assigned an HCLK section
                    auto alias_index = std::pair<IdString, int>(hclk_driver->name, alias_count);
                    alias_cells.push_back(alias_index);
                    alias_count++;

                    for (auto option : these_options) {
                        bel_cell_map[option].insert(alias_index);
                    }
                }
            }
        }
    }

    // First matching. We use the upper CLKDIV2 as the ID for an HCLK
    std::map<IdStringList, std::set<IdString>> clkdiv_graph;
    for (auto bel_cell_candidates : bel_cell_map) {
        auto bel = bel_cell_candidates.first;
        auto hclk_id_loc = gwu.get_hclk_id(bel);
        if (constrained_clkdivs.find(hclk_id_loc) != constrained_clkdivs.end()) {
            continue;
        }
        for (auto candidate : bel_cell_candidates.second) {
            auto ci = ctx->cells.at(candidate.first).get();
            if ((ci->type != id_CLKDIV) || ci->attrs.count(id_BEL)) {
                continue;
            }
            clkdiv_graph[hclk_id_loc].insert(candidate.first);
        }
    }

    if (ctx->debug) {
        log_info("<-----CUSTOM HCLK PLACER: Constrained CLKDIVs----->\n");
        for (auto match_pair : constrained_clkdivs) {
            log_info("%s cell <-----> CLKDIV at HCLK %s\n", match_pair.second.c_str(ctx), match_pair.second.c_str(ctx));
        }
        log("\n");
    }

    auto matching = gwu.find_maximum_bipartite_matching<IdStringList, IdString>(
            clkdiv_graph); // these will serve as constraints
    constrained_clkdivs.insert(matching.begin(), matching.end());

    if (ctx->debug) {
        log_info("<-----CUSTOM HCLK PLACER: First Matching(CLKDIV) Results----->\n");
        for (auto match_pair : matching) {
            log_info("%s cell <-----> CLKDIV at HCLK %s\n", match_pair.second.c_str(ctx), match_pair.second.c_str(ctx));
        }
        log("\n");
    }

    // Refine matching to HCLK section, based on what connections actually exist
    std::map<IdString, std::pair<IdString, int>> true_clkdivs;
    std::set<BelId> used_bels;
    for (auto constr_pair : constrained_clkdivs) {
        BelId option0 = ctx->getBelByName(constr_pair.first);
        BelId option1 = gwu.get_other_hclk_clkdiv2(option0);

        // On the GW1N-9 devices, only the lower CLKDIV can be fed by a CLKDIV2
        std::vector<BelId> options = {option1, option0};
        if (chip.str(ctx) == "GW1N-9C") {
            auto ci = ctx->cells.at(constr_pair.second).get();
            for (auto cluster_child_cell : ci->constr_children)
                if (cluster_child_cell->type == id_CLKDIV2 && options.back() == option0) {
                    options.pop_back();
                    break;
                }
        }

        bool placed = false;
        for (auto option : options) {
            if (placed || (used_bels.find(option) != used_bels.end()))
                continue;
            for (auto option_cell : bel_cell_map[option]) {
                if ((option_cell.first != constr_pair.second) ||
                    (true_clkdivs.find(option_cell.first) != true_clkdivs.end()))
                    continue;
                final_placement[option_cell] = option;
                true_clkdivs[option_cell.first] = option_cell;
                used_bels.insert(option);
                placed = true;
                break;
            }
        }
        // This must be a constrained CLKDIV that either does not serve IOLOGIC Or
        // does not have a direct (HCLK-FCLK) connection IOLOGIC it serves
        // We create a new alias to represent this
        if (!placed) {
            auto new_alias = std::pair<IdString, int>(constr_pair.second, -1);
            for (auto option : options)
                bel_cell_map[option].insert(new_alias);
            alias_cells.push_back(new_alias);
            true_clkdivs[constr_pair.second] = new_alias;
        }
    }

    // Second Matching for CLKDIV2 and routing reservation
    std::map<IdStringList, std::set<std::pair<IdString, int>>> full_hclk_graph;
    for (auto bel_cell_candidates : bel_cell_map) {
        auto bel = bel_cell_candidates.first;
        auto bel_name = ctx->getBelName(bel);
        if (!used_bels.count(bel)) {
            for (auto candidate : bel_cell_candidates.second) {
                if (((candidate.second == -1) || (!true_clkdivs.count(candidate.first)) ||
                     !(true_clkdivs[candidate.first] == candidate))) {
                    full_hclk_graph[bel_name].insert(candidate);
                }
            }
        }
    }

    auto full_matching = gwu.find_maximum_bipartite_matching(full_hclk_graph);
    for (auto belname_cellalias : full_matching) {
        auto bel = ctx->getBelByName(belname_cellalias.first);
        NPNR_ASSERT(!used_bels.count(bel));
        final_placement[belname_cellalias.second] = bel;
    }

    if (ctx->debug) {
        log_info("<-----CUSTOM HCLK PLACER: Second Matching(CLKDIV2 and Routing) Results------>\n");
        for (auto match_pair : full_matching) {
            auto alias = match_pair.second;
            auto bel = match_pair.first;
            auto cell_type = ctx->cells.at(alias.first).get()->type;
            log_info("%s cell %s Alias %d <-----> HCLK Section at %s\n", cell_type.c_str(ctx), alias.first.c_str(ctx),
                     alias.second, bel.str(ctx).c_str());
        }
        log("\n");
    }

    for (auto cell_alias : alias_cells) {
        auto ci = ctx->cells.at(cell_alias.first).get();

        if (final_placement.find(cell_alias) == final_placement.end() && ctx->debug)
            if (ci->type == id_CLKDIV2 || ci->type == id_CLKDIV)
                log_info("Custom HCLK Placer: Unable to place HCLK cell %s; no BELs available to implement cell type "
                         "%s\n",
                         ci->name.c_str(ctx), ci->type.c_str(ctx));
            else
                log_info("Custom HCLK Placer: Unable to guarantee route for HCLK signal from %s to IOLOGIC\n",
                         ci->name.c_str(ctx));

        else {
            auto placement = final_placement[cell_alias];
            if (ctx->debug)
                log_info("Custom HCLK Placer: Placing %s Alias %d at %s\n", cell_alias.first.c_str(ctx),
                         cell_alias.second, ctx->nameOfBel(placement));
            if (ci->type == id_CLKDIV2)
                ctx->bindBel(placement, ci, STRENGTH_LOCKED);

            else if ((ci->type == id_CLKDIV) && (true_clkdivs[cell_alias.first] == cell_alias)) {
                NetInfo *in = ci->getPort(id_HCLKIN);
                if (in && in->driver.cell->type == id_CLKDIV2) {
                    ctx->bindBel(placement, in->driver.cell, STRENGTH_LOCKED);
                }
                auto clkdiv_bel = gwu.get_clkdiv_for_clkdiv2(placement);
                ctx->bindBel(clkdiv_bel, ci, STRENGTH_LOCKED);
            } else {
                if (ctx->debug)
                    log_info("Custom HCLK Placer: Reserving HCLK %s to route clock from %s\n",
                             ctx->nameOfBel(placement), ci->name.c_str(ctx));
                routing_reserved_hclk_sections.insert(placement);
            }
        }
        if (ci->attrs.count(id_BEL))
            ci->unsetAttr(id_BEL);
    }
}

// The chain of a DSP cluster (SO->SI, SBO->SBI, SOA->SIA, CASO->CASI) is hard wired: it runs along one DSP row and
// occupies consecutive macros. The placer places the clusters one by one at the first legal place near the analytic
// solution and never moves a placed cluster again (ripping up clusters is switched off). If the chains nearly fill the
// DSP rows, a chain that lands in the middle of a row (or in the second macro of a block) leaves holes that are too
// short for the next chain, and the placer then loops until its attempt limit ("Unable to find legal placement").
// Here the chains are placed first, by a depth first search over all legal root bels (longest chain first, rows
// from the first, within a row from the left), checking every placement with the normal validity rules.
// Mode (--vopt dsp-prepack=): off, on, auto (default): only when the free macros are fewer than the macros of
// the longest chain. A root cell with a BEL attribute or a DSP_ROW attribute restricts the candidates.
void GowinImpl::prepack_dsp_chains()
{
    std::string mode = "auto";
    if (ctx->args.options.count("dsp-prepack")) {
        mode = ctx->args.options["dsp-prepack"].as<std::string>();
    }
    if (mode == "off") {
        return;
    }
    if (mode != "on" && mode != "auto") {
        log_error("--vopt dsp-prepack: unknown mode '%s' (auto, on, off)\n", mode.c_str());
    }
    struct Chain
    {
        CellInfo *root;
        int macros = 0;
        std::vector<std::vector<std::pair<CellInfo *, BelId>>> cand;
    };
    std::vector<Chain> chains;
    int free_macros = 0, single_dsp = 0, halves = 0; // halves: 18-bit DSP slots needed by all unplaced DSP cells
    for (auto bel : ctx->getBels()) {
        Loc loc = ctx->getBelLocation(bel);
        if ((loc.z == BelZ::DSP_0_Z || loc.z == BelZ::DSP_1_Z) && ctx->checkBelAvail(bel)) {
            ++free_macros;
        }
    }
    std::vector<CellInfo *> roots;
    for (auto &c : ctx->cells) {
        CellInfo *ci = c.second.get();
        if (!is_dsp(ci) || ci->cluster != ci->name || ci->bel != BelId()) {
            continue;
        }
        int real = 1;
        for (auto child : ci->constr_children) {
            if (child->type != id_DUMMY_CELL && !child->attrs.count(ctx->id("PADD_TO_MULT"))) {
                ++real;
            }
        }
        if (real >= 2) {
            roots.push_back(ci);
        } else {
            ++single_dsp;
        }
        halves += dsp_cluster_halves(ci);
    }
    for (auto &c : ctx->cells) {
        CellInfo *ci = c.second.get();
        if (is_dsp(ci) && ci->cluster == ClusterId() && ci->bel == BelId()) {
            ++single_dsp;
            halves += dsp_cluster_halves(ci);
        }
    }
    if (roots.empty()) {
        return;
    }
    std::sort(roots.begin(), roots.end(), [](CellInfo *a, CellInfo *b) { return a->name.index < b->name.index; });
    IdString id_bel = ctx->id("BEL");
    for (CellInfo *root : roots) {
        Chain ch;
        ch.root = root;
        std::vector<BelId> root_bels;
        if (root->attrs.count(id_bel)) {
            BelId b = ctx->getBelByNameStr(root->attrs.at(id_bel).as_string());
            if (b == BelId()) {
                log_error("No Bel named '%s' located for this chip (processing BEL attribute on '%s')\n",
                          root->attrs.at(id_bel).as_string().c_str(), ctx->nameOf(root));
            }
            root_bels.push_back(b);
        } else {
            for (auto bel : ctx->getBels()) {
                if (isValidBelForCellType(root->type, bel) && ctx->checkBelAvail(bel)) {
                    root_bels.push_back(bel);
                }
            }
        }
        for (BelId rb : root_bels) {
            std::vector<std::pair<CellInfo *, BelId>> placement;
            if (!getClusterPlacement(root->cluster, rb, placement)) {
                continue;
            }
            pool<BelId> seen;
            bool ok = true;
            pool<std::tuple<int, int, int>> macros;
            for (auto &p : placement) {
                if (!seen.insert(p.second).second || !ctx->checkBelAvail(p.second)) {
                    ok = false;
                    break;
                }
                Loc l = ctx->getBelLocation(p.second);
                macros.insert(std::make_tuple(l.x, l.y, gwu.get_dsp_macro(l.z)));
            }
            if (!ok) {
                continue;
            }
            // macros of the chain: the fewest over its legal roots (a root in slot 1 can need one more)
            ch.macros = ch.cand.empty() ? int(macros.size()) : std::min(ch.macros, int(macros.size()));
            ch.cand.push_back(placement);
        }
        if (ch.cand.empty()) {
            log_warning("DSP chain headed by %s (%d cells) has no legal place on this device.\n", ctx->nameOf(root),
                        int(root->constr_children.size() + 1));
            return; // the placer reports it
        }
        chains.push_back(std::move(ch));
    }
    int need = 0, longest = 0;
    for (auto &ch : chains) {
        need += ch.macros;
        longest = std::max(longest, ch.macros);
    }
    // the DSP cells that are not in a chain occupy macros too: at least half a macro per 18-bit slot (a free slot in
    // the last macro of a chain can take a single cell)
    need = std::max(need, (halves + 1) / 2);
    // a BEL attribute on the head of a chain is only honoured here: the placer binds the head and leaves the rest
    // of the cluster unplaced
    bool bel_constrained = false;
    for (auto &ch : chains) {
        bel_constrained |= ch.root->attrs.count(id_bel) != 0;
    }
    if (mode == "auto" && !bel_constrained && free_macros - need >= longest) {
        return;
    }
    // candidates: rows from the first, within a row from the left, lowest z first
    for (auto &ch : chains) {
        std::stable_sort(ch.cand.begin(), ch.cand.end(), [&](const auto &a, const auto &b) {
            Loc la = ctx->getBelLocation(a.front().second), lb = ctx->getBelLocation(b.front().second);
            return std::make_tuple(la.y, la.x, la.z) < std::make_tuple(lb.y, lb.x, lb.z);
        });
    }
    // longest chains first, then fewer candidates (rows pinned by DSP_ROW / BEL), then by name
    std::stable_sort(chains.begin(), chains.end(), [](const Chain &a, const Chain &b) {
        if (a.macros != b.macros)
            return a.macros > b.macros;
        return a.cand.size() < b.cand.size();
    });
    log_info("Pre-placing %d DSP chains (all DSP cells need at least %d macros of %d free, longest chain %d macros, %d "
             "other DSP cells)\n",
             int(chains.size()), need, free_macros, longest, single_dsp);
    long nodes = 0;
    const long node_limit = 2000000;
    std::function<bool(size_t)> dfs = [&](size_t k) -> bool {
        if (k == chains.size()) {
            return true;
        }
        for (auto &cand : chains[k].cand) {
            if (++nodes > node_limit) {
                return false;
            }
            bool avail = true;
            for (auto &p : cand) {
                if (!ctx->checkBelAvail(p.second)) {
                    avail = false;
                    break;
                }
            }
            if (!avail) {
                continue;
            }
            for (auto &p : cand) {
                ctx->bindBel(p.second, p.first, STRENGTH_USER);
            }
            bool ok = true;
            for (auto &p : cand) {
                if (!ctx->isBelLocationValid(p.second)) {
                    ok = false;
                    break;
                }
            }
            if (ok && dfs(k + 1)) {
                return true;
            }
            for (auto &p : cand) {
                ctx->unbindBel(p.second);
            }
            if (nodes > node_limit) {
                return false;
            }
        }
        return false;
    };
    if (!dfs(0)) {
        log_warning("DSP chain pre-placement found no solution (%ld candidates tried); the placer will try on its "
                    "own.\n",
                    nodes);
        return;
    }
    for (auto &ch : chains) {
        if (ch.root->attrs.count(id_bel)) {
            ch.root->unsetAttr(id_bel); // the placer must not bind it a second time
        }
        Loc l = ctx->getBelLocation(ch.root->bel);
        log_info("  DSP chain %s: %d macros, row Y=%d, first macro X=%d\n", ctx->nameOf(ch.root), ch.macros, l.y, l.x);
    }
}

// Diagnostics for DSP chains. A chain is a placement cluster (head + constr_children); it runs along one DSP row,
// so the number of macros of the longest chain and the lengths of all chains against the row length decide
// whether the design can be placed at all - the placer itself only says "Unable to find legal placement".
void GowinImpl::report_dsp_chains() const
{
    dict<int, int> row_macros; // row Y -> number of DSP macros in the row
    for (auto bel : ctx->getBels()) {
        Loc loc = ctx->getBelLocation(bel);
        if (loc.z == BelZ::DSP_0_Z || loc.z == BelZ::DSP_1_Z) {
            ++row_macros[loc.y];
        }
    }
    if (row_macros.empty()) {
        return;
    }
    struct Chain
    {
        CellInfo *root;
        int elements, macros, row;
    };
    std::vector<Chain> chains;
    std::vector<CellInfo *> roots;
    for (auto &c : ctx->cells) {
        CellInfo *ci = c.second.get();
        if (is_dsp(ci) && ci->cluster == ci->name) {
            roots.push_back(ci);
        }
    }
    std::sort(roots.begin(), roots.end(), [](CellInfo *a, CellInfo *b) { return a->name.index < b->name.index; });
    int singles = 0, halves = 0; // halves: 18-bit DSP slots needed by all DSP cells
    for (auto &c : ctx->cells) {
        CellInfo *ci = c.second.get();
        if (is_dsp(ci) && ci->cluster == ClusterId()) {
            ++singles;
            halves += dsp_cluster_halves(ci);
        }
    }
    for (CellInfo *root : roots) {
        halves += dsp_cluster_halves(root);
        int elements = 1;
        for (auto child : root->constr_children) {
            if (child->type != id_DUMMY_CELL && !child->attrs.count(ctx->id("PADD_TO_MULT"))) {
                ++elements;
            }
        }
        if (elements < 2) {
            ++singles;
            continue;
        }
        // macros of the chain: from the first legal root bel
        int macros = 0;
        for (auto bel : ctx->getBels()) {
            std::vector<std::pair<CellInfo *, BelId>> placement;
            if (!isValidBelForCellType(root->type, bel) || !getClusterPlacement(root->cluster, bel, placement)) {
                continue;
            }
            pool<std::tuple<int, int, int>> m;
            for (auto &p : placement) {
                Loc l = ctx->getBelLocation(p.second);
                m.insert(std::make_tuple(l.x, l.y, gwu.get_dsp_macro(l.z)));
            }
            macros = int(m.size());
            break;
        }
        int row = -1;
        auto it = root->attrs.find(ctx->id("DSP_ROW"));
        if (it != root->attrs.end()) {
            row = it->second.is_string ? int(std::strtol(it->second.as_string().c_str(), nullptr, 0))
                                       : int(it->second.as_int64());
        }
        chains.push_back(Chain{root, elements, macros, row});
    }
    if (chains.empty()) {
        return;
    }
    std::vector<int> ys;
    int total = 0;
    for (auto &r : row_macros) {
        ys.push_back(r.first);
        total += r.second;
    }
    std::sort(ys.begin(), ys.end());
    std::string rows_str;
    for (int y : ys) {
        rows_str += " Y=" + std::to_string(y) + ":" + std::to_string(row_macros.at(y)) + " macros";
    }
    log_info("DSP: %d rows (%s ), %d DSP chains, %d other DSP cells\n", int(ys.size()), rows_str.c_str() + 1,
             int(chains.size()), singles);
    int need = 0;
    bool fits_row = true;
    for (auto &ch : chains) {
        log_info("  chain %s: %s, %d elements, %d macros%s\n", ctx->nameOf(ch.root), ch.root->type.c_str(ctx),
                 ch.elements, ch.macros, ch.row >= 0 ? " (DSP_ROW set)" : "");
        need += ch.macros;
        if (ch.macros == 0) {
            log_warning("DSP chain %s (%d elements) does not fit anywhere on this device.\n", ctx->nameOf(ch.root),
                        ch.elements);
            fits_row = false;
        } else if (ch.macros > row_macros.at(ys.front()) && ch.macros > row_macros.at(ys.back())) {
            fits_row = false;
        }
    }
    // lower bound for all DSP cells: the chains, and half a macro per 18-bit slot of every DSP cell
    int need_all = std::max(need, (halves + 1) / 2);
    log_info("  the chains need %d of %d DSP macros, all DSP cells at least %d\n", need, total, need_all);
    // can the chains be distributed over the rows (a chain stays in one row)? simple exact search
    std::vector<int> order(chains.size());
    for (size_t i = 0; i < order.size(); ++i) {
        order[i] = int(i);
    }
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return chains[a].macros > chains[b].macros; });
    std::vector<int> cap;
    for (int y : ys) {
        cap.push_back(row_macros.at(y));
    }
    long nodes = 0;
    std::function<bool(size_t)> fit = [&](size_t k) -> bool {
        if (k == order.size()) {
            return true;
        }
        if (++nodes > 200000) {
            return true; // give up silently, no claim
        }
        const Chain &ch = chains[order[k]];
        for (size_t r = 0; r < cap.size(); ++r) {
            if (ch.row >= 0 && ch.row != int(r) && ch.row != ys[r]) {
                continue;
            }
            if (cap[r] < ch.macros) {
                continue;
            }
            cap[r] -= ch.macros;
            bool ok = fit(k + 1);
            cap[r] += ch.macros;
            if (ok) {
                return true;
            }
        }
        return false;
    };
    if (need_all > total) {
        log_warning("The DSP cells need at least %d DSP macros (chains: %d), the device has only %d: the placer will "
                    "fail.\n",
                    need_all, need, total);
    } else if (!fits_row || !fit(0)) {
        log_warning("The DSP chains cannot be distributed over the DSP rows (a chain cannot leave its row, rows have "
                    "room for %d macros each at most): the placer will fail.\n",
                    row_macros.at(ys.front()));
    } else if (total - need_all < 1 || need_all * 10 > total * 9) {
        log_warning("The DSP cells use at least %d of %d DSP macros (chains: %d): the greedy placer may fail to find a "
                    "place for all of them (a chain cannot leave its row).\n",
                    need_all, total, need);
    }
}

int GowinImpl::dsp_cluster_halves(const CellInfo *ci) const
{
    if (ci->cluster == ClusterId()) {
        return 1; // stand-alone 9/18-bit cell
    }
    for (auto bel : ctx->getBels()) {
        std::vector<std::pair<CellInfo *, BelId>> placement;
        if (!isValidBelForCellType(ci->type, bel) || !getClusterPlacement(ci->cluster, bel, placement)) {
            continue;
        }
        pool<std::tuple<int, int, int>> halves;
        for (auto &p : placement) {
            Loc l = ctx->getBelLocation(p.second);
            halves.insert(std::make_tuple(l.x, l.y, (l.z & 0x20) | gwu.get_dsp_18_idx(l.z)));
        }
        return int(halves.size());
    }
    return 2;
}

void GowinImpl::report_dsp_rows() const
{
    dict<int, int> row_total;
    dict<std::tuple<int, int>, std::pair<int, int>> macro_use; // (y, x*2+macro) -> (chain cells, other cells)
    for (auto bel : ctx->getBels()) {
        Loc loc = ctx->getBelLocation(bel);
        if (loc.z == BelZ::DSP_0_Z || loc.z == BelZ::DSP_1_Z) {
            ++row_total[loc.y];
        }
    }
    if (row_total.empty()) {
        return;
    }
    dict<int, pool<std::tuple<int, int>>> row_used;
    dict<int, pool<std::tuple<int, int>>> row_chain;
    for (auto &c : ctx->cells) {
        CellInfo *ci = c.second.get();
        if (ci->bel == BelId() || !is_dsp(ci)) {
            continue;
        }
        Loc l = ctx->getBelLocation(ci->bel);
        auto key = std::make_tuple(l.x, int(gwu.get_dsp_macro_num(l.z)));
        row_used[l.y].insert(key);
        if (ci->cluster != ClusterId() && ctx->getClusterRootCell(ci->cluster)->constr_children.size() > 1) {
            row_chain[l.y].insert(key);
        }
    }
    std::vector<int> ys;
    for (auto &r : row_total) {
        ys.push_back(r.first);
    }
    std::sort(ys.begin(), ys.end());
    for (int y : ys) {
        log_info("DSP row Y=%d: %d of %d macros used (%d by clusters with several cells)\n", y,
                 int(row_used[y].size()), row_total.at(y), int(row_chain[y].size()));
    }
}

void GowinImpl::prePlace()
{
    place_constrained_hclk_cells();
    ctx->assignArchInfo();
    assign_cell_info();
    {
        std::set<int> rows;
        for (auto bel : ctx->getBels()) {
            Loc loc = ctx->getBelLocation(bel);
            if (loc.z == BelZ::DSP_Z) {
                rows.insert(loc.y);
            }
        }
        dsp_rows.assign(rows.begin(), rows.end());
    }
    fast_logic_cell.reset(ctx->getGridDimX(), ctx->getGridDimY());
    for (auto bel : ctx->getBels()) {
        if (ctx->getBelType(bel) == id_LUT4) {
            Loc loc = ctx->getBelLocation(bel);
            fast_logic_cell.at(loc.x, loc.y).resize(37);
        }
    }
    // The placers bind every cell with a BEL attribute on its own (HeAP place_constraints), also a cell that is
    // only a member of a DSP cluster (a chain element or a PADD18 packed into its MULTADDALU18X18). Such a cell
    // would leave its cluster and the chain would be cut without any error. Only the cluster root may carry BEL.
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!is_dsp(ci) || ci->cluster == ClusterId() || ci->cluster == ci->name || !ci->attrs.count(id_BEL)) {
            continue;
        }
        CellInfo *root = ctx->cells.at(ci->cluster).get();
        log_error("BEL attribute '%s' on DSP cell '%s', which is placed together with DSP cell '%s' (DSP chain or "
                  "packed DSP macro). Only '%s' may have a BEL attribute.\n",
                  ci->attrs.at(id_BEL).as_string().c_str(), ctx->nameOf(ci), ctx->nameOf(root), ctx->nameOf(root));
    }
    report_dsp_chains();
    prepack_dsp_chains();
}

void GowinImpl::postPlace()
{
    if (ctx->debug) {
        log_info("================== Final Placement ===================\n");
        for (auto &cell : ctx->cells) {
            auto ci = cell.second.get();
            if (ci->bel != BelId()) {
                log_info("%s: %s\n", ctx->nameOfBel(ci->bel), ctx->nameOf(ci));
            } else {
                log_info("unknown: %s\n", ctx->nameOf(ci));
            }
        }
        log_break();
    }

    report_dsp_rows();

    // adjust cell pin to bel pin mapping for DSP cells (CE, CLK and RESET pins)
    adjust_dsp_pin_mapping();
    create_passthrough_luts();
}

void GowinImpl::preRoute() { gowin_route_globals(ctx); }

void GowinImpl::postRoute()
{
    std::set<IdString> visited_hclk_users;

    for (auto &cell : ctx->cells) {
        auto ci = cell.second.get();
        if (ci->type.in(id_IOLOGICI, id_IOLOGICO, id_IOLOGIC) ||
            ((is_iologici(ci) || is_iologico(ci)) && !ci->type.in(id_ODDR, id_ODDRC, id_IDDR, id_IDDRC))) {
            if (visited_hclk_users.find(ci->name) == visited_hclk_users.end()) {
                // mark FCLK<-HCLK connections
                const NetInfo *h_net = ci->getPort(id_FCLK);
                if (h_net) {
                    for (auto &user : h_net->users) {
                        if (user.port != id_FCLK) {
                            continue;
                        }
                        user.cell->setAttr(id_IOLOGIC_FCLK, Property("UNKNOWN"));
                        visited_hclk_users.insert(user.cell->name);
                        WireId sink_wire = ctx->getNetinfoSinkWire(h_net, user, 0);
                        if (!h_net->wires.count(sink_wire)) {
                            // not routed, the router has reported it already
                            continue;
                        }
                        PipId up_pip = h_net->wires.at(sink_wire).pip;
                        IdString up_wire_name = ctx->getWireName(ctx->getPipSrcWire(up_pip))[1];
                        if (!gwu.has_5A_HCLK()) {
                            if (up_wire_name.in(id_HCLK_OUT0, id_HCLK_OUT1, id_HCLK_OUT2, id_HCLK_OUT3)) {
                                user.cell->setAttr(id_IOLOGIC_FCLK, Property(up_wire_name.str(ctx)));
                                if (ctx->debug) {
                                    log_info("set IOLOGIC_FCLK to %s\n", up_wire_name.c_str(ctx));
                                }
                            }
                        } else if (up_wire_name.in(id_HCLK00, id_HCLK10, id_HCLK20, id_HCLK30)) {
                            user.cell->setAttr(id_IOLOGIC_FCLK, Property("HCLK_OUT0"));
                        } else if (up_wire_name.in(id_HCLK01, id_HCLK11, id_HCLK21, id_HCLK31)) {
                            user.cell->setAttr(id_IOLOGIC_FCLK, Property("HCLK_OUT1"));
                        } else if (up_wire_name.in(id_HCLK02, id_HCLK12, id_HCLK22, id_HCLK32)) {
                            user.cell->setAttr(id_IOLOGIC_FCLK, Property("HCLK_OUT2"));
                        } else if (up_wire_name.in(id_HCLK03, id_HCLK13, id_HCLK23, id_HCLK33)) {
                            user.cell->setAttr(id_IOLOGIC_FCLK, Property("HCLK_OUT3"));
                        }
                        if (ctx->debug) {
                            log_info("HCLK user cell:%s, port:%s, wire:%s, pip:%s, up wire:%s\n",
                                     ctx->nameOf(user.cell), user.port.c_str(ctx),
                                     ctx->nameOfWire(ctx->getNetinfoSinkWire(h_net, user, 0)), ctx->nameOfPip(up_pip),
                                     ctx->nameOfWire(ctx->getPipSrcWire(up_pip)));
                        }
                    }
                }
            }
        } else {
            if (is_pll(ci)) {
                // CLKIN is connected to HLCK?
                NetInfo *h_net = ci->getPort(id_CLKIN);
                if (h_net == nullptr || h_net->wires.empty()) {
                    continue;
                }
                PortRef pr = {ci, id_CLKIN};
                PipId up_pip = h_net->wires.at(ctx->getNetinfoSinkWire(h_net, pr, 0)).pip;
                IdString up_wire_name = ctx->getWireName(ctx->getPipSrcWire(up_pip))[1];
                if (up_wire_name.in(id_HCLK_OUT0, id_HCLK_OUT1)) {
                    ci->setParam(id_INSEL, Property("CLKIN3"));
                } else {
                    if (up_wire_name.in(id_HCLK_OUT2, id_HCLK_OUT3)) {
                        ci->setParam(id_INSEL, Property("CLKIN4"));
                    }
                }
                // CLKFB is connected to HLCK?
                h_net = ci->getPort(id_CLKFB);
                if (h_net == nullptr || h_net->wires.empty()) {
                    continue;
                }
                pr.port = id_CLKFB;
                up_pip = h_net->wires.at(ctx->getNetinfoSinkWire(h_net, pr, 0)).pip;
                up_wire_name = ctx->getWireName(ctx->getPipSrcWire(up_pip))[1];
                if (up_wire_name.in(id_HCLK_OUT0, id_HCLK_OUT1)) {
                    ci->setParam(id_FBSEL, Property("CLKFB1"));
                } else {
                    if (up_wire_name.in(id_HCLK_OUT2, id_HCLK_OUT3)) {
                        ci->setParam(id_FBSEL, Property("CLKFB4"));
                    }
                }
            }
        }
    }
    std::vector<CellInfo *> to_remove;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type.in(id_BLOCKER_LUT, id_BLOCKER_FF)) {
            to_remove.push_back(ci);
        }
    }
    for (auto ci : to_remove) {
        auto root = ctx->cells.at(ci->cluster).get();
        root->constr_children.erase(std::remove_if(root->constr_children.begin(), root->constr_children.end(),
                                                   [&](CellInfo *c) { return c == ci; }));
        ctx->cells.erase(ci->name);
    }
}

bool GowinImpl::isBelLocationValid(BelId bel, bool explain_invalid) const
{
    Loc l = ctx->getBelLocation(bel);
    IdString bel_type = ctx->getBelType(bel);
    if (!ctx->getBoundBelCell(bel)) {
        return true;
    }
    switch (bel_type.hash()) {
    case ID_LUT4: /* fall-through */
    case ID_DFF:
        return slice_valid(l.x, l.y, l.z / 2);
    case ID_ALU:
        return slice_valid(l.x, l.y, l.z - BelZ::ALU0_Z);
    case ID_RAM16SDP4:
        return slice_valid(l.x, l.y, 0);
    case ID_MUX2_LUT5:
        return slice_valid(l.x, l.y, (l.z - BelZ::MUX20_Z) / 2);
    case ID_MUX2_LUT6:
        return slice_valid(l.x, l.y, (l.z - BelZ::MUX21_Z) / 2 + 1);
    case ID_MUX2_LUT7:
        return slice_valid(l.x, l.y, 3);
    case ID_MUX2_LUT8:
        return slice_valid(l.x, l.y, 7);
    case ID_PADD9:           /* fall-through */
    case ID_PADD18:          /* fall-through */
    case ID_MULT9X9:         /* fall-through */
    case ID_MULT12X12:       /* fall-through */
    case ID_MULT18X18:       /* fall-through */
    case ID_MULTADDALU18X18: /* fall-through */
    case ID_MULTALU18X18:    /* fall-through */
    case ID_MULTALU36X18:    /* fall-through */
    case ID_MULT36X36:       /* fall-through */
    case ID_ALU54D:
        return dsp_valid(l, bel_type, explain_invalid);
    case ID_CLKDIV2: /* fall-through */
    case ID_CLKDIV:
        if (gwu.has_5A_HCLK()) {
            return true;
        }
        return hclk_valid(bel, bel_type);
    }
    return true;
}

// Bel bucket functions
IdString GowinImpl::getBelBucketForCellType(IdString cell_type) const
{
    if (cell_type.in(id_IBUF, id_OBUF)) {
        return id_IOB;
    }
    if (cell_type.in(id_MIPI_OBUF, id_MIPI_OBUF_A)) {
        return id_MIPI_OBUF;
    }
    if (type_is_lut(cell_type) || cell_type == id_BLOCKER_LUT) {
        return id_LUT4;
    }
    if (type_is_dff(cell_type) || cell_type == id_BLOCKER_FF) {
        return id_DFF;
    }
    if (type_is_ssram(cell_type)) {
        return id_RAM16SDP4;
    }
    if (type_is_iologici(cell_type)) {
        return id_IOLOGICI;
    }
    if (type_is_iologico(cell_type)) {
        return id_IOLOGICO;
    }
    if (type_is_bsram(cell_type)) {
        return id_BSRAM;
    }
    if (cell_type == id_GOWIN_GND) {
        return id_GND;
    }
    if (cell_type == id_GOWIN_VCC) {
        return id_VCC;
    }
    return cell_type;
}

bool GowinImpl::isValidBelForCellType(IdString cell_type, BelId bel) const
{
    if (cell_type == id_DUMMY_CELL) {
        return true;
    }

    IdString bel_type = ctx->getBelType(bel);
    if (bel_type == id_IOB) {
        return cell_type.in(id_IBUF, id_OBUF);
    }
    if (bel_type == id_MIPI_OBUF) {
        return cell_type.in(id_MIPI_OBUF, id_MIPI_OBUF_A);
    }
    if (bel_type == id_LUT4) {
        return type_is_lut(cell_type) || cell_type == id_BLOCKER_LUT;
    }
    if (bel_type == id_DFF) {
        return type_is_dff(cell_type) || cell_type == id_BLOCKER_FF;
    }
    if (bel_type == id_RAM16SDP4) {
        return type_is_ssram(cell_type);
    }
    if (bel_type == id_IOLOGICI) {
        return type_is_iologici(cell_type);
    }
    if (bel_type == id_IOLOGICO) {
        return type_is_iologico(cell_type);
    }
    if (bel_type == id_BSRAM) {
        return type_is_bsram(cell_type);
    }
    if (bel_type == id_GND) {
        return cell_type == id_GOWIN_GND;
    }
    if (bel_type == id_VCC) {
        return cell_type == id_GOWIN_VCC;
    }
    return (bel_type == cell_type);
}

void GowinImpl::assign_cell_info()
{
    fast_cell_info.resize(ctx->cells.size());
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        auto &fc = fast_cell_info.at(ci->flat_index);
        if (is_lut(ci)) {
            fc.lut_f = ci->getPort(id_F);
            continue;
        }
        if (is_dff(ci)) {
            fc.ff_d = ci->getPort(id_D);
            fc.ff_clk = ci->getPort(id_CLK);
            fc.ff_ce = ci->getPort(id_CE);
            for (IdString port : {id_SET, id_RESET, id_PRESET, id_CLEAR}) {
                fc.ff_lsr = ci->getPort(port);
                if (fc.ff_lsr != nullptr) {
                    break;
                }
            }
            continue;
        }
        if (is_alu(ci)) {
            fc.alu_sum = ci->getPort(id_SUM);
            continue;
        }
        auto get_net = [&](IdString port_id) {
            NetInfo *ni = ci->getPort(port_id);
            if (ni != nullptr && ni->driver.cell == nullptr) {
                ni = nullptr;
            }
            return ni;
        };
        if (is_dsp(ci)) {
            fc.dsp_reset = get_net(id_RESET);
            fc.dsp_clk = get_net(id_CLK);
            fc.dsp_ce = get_net(id_CE);
            fc.dsp_asign = get_net(id_ASIGN);
            fc.dsp_bsign = get_net(id_BSIGN);
            fc.dsp_asel = get_net(id_ASEL);
            fc.dsp_bsel = get_net(id_BSEL);
            fc.dsp_soa_reg = ci->params.count(id_SOA_REG) && ci->params.at(id_SOA_REG).as_int64() == 1;
            fc.dsp_soreg = ci->params.count(id_SOREG) && ci->params.at(id_SOREG).as_int64() == 1;
            fc.dsp_5a_clk0 = get_net(id_CLK0);
            fc.dsp_5a_clk1 = get_net(id_CLK1);
            fc.dsp_5a_ce0 = get_net(id_CE0);
            fc.dsp_5a_ce1 = get_net(id_CE1);
            fc.dsp_5a_reset0 = get_net(id_RESET0);
            fc.dsp_5a_reset1 = get_net(id_RESET1);
        }
    }
}

// If there is an unused LUT next to the DFF, use its inputs for the D input
void GowinImpl::create_passthrough_luts(void)
{
    std::vector<std::unique_ptr<CellInfo>> new_cells;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (is_dff(ci)) {
            Loc loc = ctx->getBelLocation(ci->bel);
            BelId lut_bel = ctx->getBelByLocation(Loc(loc.x, loc.y, loc.z - 1));
            CellInfo *lut = ctx->getBoundBelCell(lut_bel);
            CellInfo *alu = ctx->getBoundBelCell(ctx->getBelByLocation(Loc(loc.x, loc.y, loc.z / 2 + BelZ::ALU0_Z)));
            const CellInfo *ramw = ctx->getBoundBelCell(ctx->getBelByLocation(Loc(loc.x, loc.y, BelZ::RAMW_Z)));

            if (!(lut || alu || ramw)) {
                if (ctx->debug) {
                    log_info("Found an unused LUT:%s, ", ctx->nameOfBel(lut_bel));
                }
                // make LUT
                auto lut_cell = gwu.create_cell(gwu.create_aux_name(ci->name, 0, "_passthrough_lut$"), id_LUT4);
                CellInfo *lut = lut_cell.get();
                NetInfo *d_net = ci->getPort(id_D);
                NPNR_ASSERT(d_net != nullptr);

                if (d_net->name == ctx->id("$PACKER_GND") || d_net->name == ctx->id("$PACKER_VCC")) {
                    if (ctx->debug) {
                        log_info("make a constant %s.\n", d_net->name == ctx->id("$PACKER_VCC") ? "VCC" : "GND");
                    }
                    ci->disconnectPort(id_D);
                    if (d_net->name == ctx->id("$PACKER_GND")) {
                        lut->setParam(id_INIT, 0x0000);
                    } else {
                        lut->setParam(id_INIT, 0xffff);
                    }
                } else {
                    if (ctx->debug) {
                        log_info("make a pass-through.\n");
                    }
                    IdString lut_input = id_I3;
                    int lut_init = 0xff00;

                    lut->addInput(lut_input);
                    lut->cell_bel_pins[lut_input].clear();
                    lut->cell_bel_pins.at(lut_input).push_back(lut_input);
                    ci->movePortTo(id_D, lut, lut_input);
                    lut->setParam(id_INIT, lut_init);
                }
                lut->addOutput(id_F);
                lut->cell_bel_pins[id_F].clear();
                lut->cell_bel_pins.at(id_F).push_back(id_F);
                ci->connectPorts(id_D, lut, id_F);

                ctx->bindBel(lut_bel, lut, PlaceStrength::STRENGTH_LOCKED);
                // assignArchInfo() has run already, without the timing index the LUT is not timed
                if (ctx->speed_grade)
                    lut->timing_index = ctx->get_cell_timing_idx(id_LUT4);
                new_cells.push_back(std::move(lut_cell));
            }
        }
    }
    for (auto &cell : new_cells) {
        ctx->cells[cell->name] = std::move(cell);
    }
}

// DFFs must be same type or compatible
inline bool incompatible_ffs(const CellInfo *ff, const CellInfo *adj_ff)
{
    return ff->type != adj_ff->type &&
           ((ff->type == id_DFFS && adj_ff->type != id_DFFR) || (ff->type == id_DFFR && adj_ff->type != id_DFFS) ||
            (ff->type == id_DFFSE && adj_ff->type != id_DFFRE) || (ff->type == id_DFFRE && adj_ff->type != id_DFFSE) ||
            (ff->type == id_DFFP && adj_ff->type != id_DFFC) || (ff->type == id_DFFC && adj_ff->type != id_DFFP) ||
            (ff->type == id_DFFPE && adj_ff->type != id_DFFCE) || (ff->type == id_DFFCE && adj_ff->type != id_DFFPE) ||
            (ff->type == id_DFFNS && adj_ff->type != id_DFFNR) || (ff->type == id_DFFNR && adj_ff->type != id_DFFNS) ||
            (ff->type == id_DFFNSE && adj_ff->type != id_DFFNRE) ||
            (ff->type == id_DFFNRE && adj_ff->type != id_DFFNSE) ||
            (ff->type == id_DFFNP && adj_ff->type != id_DFFNC) || (ff->type == id_DFFNC && adj_ff->type != id_DFFNP) ||
            (ff->type == id_DFFNPE && adj_ff->type != id_DFFNCE) ||
            (ff->type == id_DFFNCE && adj_ff->type != id_DFFNPE) || (ff->type == id_DFF && adj_ff->type != id_DFF) ||
            (ff->type == id_DFFE && adj_ff->type != id_DFFE) || (ff->type == id_DFFN && adj_ff->type != id_DFFN) ||
            (ff->type == id_DFFNE && adj_ff->type != id_DFFNE));
}

// The DSP_ROW attribute (an integer, set on any cell of a DSP chain: the packer moves it to the head of the chain)
// forces the cell, or the whole chain, into one DSP row: the value is the index of the row (0 = the row with the
// smallest tile Y; GW2A-18C: 0 -> Y=18, 1 -> Y=36) or, if it is not an index, the tile Y of the row.
bool GowinImpl::dsp_row_ok(const CellInfo *ci, int y) const
{
    auto it = ci->attrs.find(ctx->id("DSP_ROW"));
    if (it == ci->attrs.end() || dsp_rows.empty()) {
        return true;
    }
    int64_t v = it->second.is_string ? std::strtoll(it->second.as_string().c_str(), nullptr, 0) : it->second.as_int64();
    int row_y = (v >= 0 && v < int64_t(dsp_rows.size())) ? dsp_rows.at(v) : int(v);
    return y == row_y;
}

// placement validation
bool GowinImpl::dsp_valid(Loc l, IdString bel_type, bool explain_invalid) const
{
    const CellInfo *dsp = ctx->getBoundBelCell(ctx->getBelByLocation(l));
    const auto &dsp_data = fast_cell_info.at(dsp->flat_index);

    if (!dsp_row_ok(dsp, l.y)) {
        if (explain_invalid) {
            log_nonfatal_error("The DSP_ROW attribute of the cell does not allow row Y=%d.\n", l.y);
        }
        return false;
    }

    BelId dsp_macro_bel = ctx->getBelByLocation(Loc(l.x, l.y, gwu.get_dsp_macro(l.z)));
    if (dsp_info.count(dsp_macro_bel)) {
        if (dsp_info.at(dsp_macro_bel).mode9bit && dsp_info.at(dsp_macro_bel).mode18bit) {
            if (explain_invalid) {
                log_nonfatal_error("Different operand lengths (9 and 18) are not permitted in one DSP macro.\n");
            }
            return false;
        }
    }

    // PADD18/PADD9 whose DOUT goes to the fabric cannot share a macro with a MULTADDALU/MULTALU/ALU54D:
    // their output pins are the same physical wires (router: "two nets with same source wire").
    // Measured: the vendor tool puts such a PADD in another macro/column. A PADD18 packed into the MULT
    // macro (PADD_TO_MULT) has no fabric DOUT and is fine.
    {
        auto big_mult = [](const CellInfo *c) {
            return c->type.in(id_MULTADDALU18X18, id_MULTALU18X18, id_MULTALU36X18, id_ALU54D);
        };
        auto fabric_padd = [&](const CellInfo *c) {
            return c->type.in(id_PADD18, id_PADD9) && !c->attrs.count(ctx->id("PADD_TO_MULT"));
        };
        int macro = gwu.get_dsp_macro(l.z);
        bool a_big = big_mult(dsp), a_padd = fabric_padd(dsp);
        if (a_big || a_padd) {
            for (auto &b2c : dsp_bel2cell) {
                const CellInfo *other = b2c.second;
                if (other == nullptr || other == dsp) {
                    continue;
                }
                Loc ol = ctx->getBelLocation(b2c.first);
                if (ol.x != l.x || ol.y != l.y || gwu.get_dsp_macro(ol.z) != macro) {
                    continue;
                }
                if ((a_big && fabric_padd(other)) || (a_padd && big_mult(other))) {
                    if (explain_invalid) {
                        log_nonfatal_error("A PADD with fabric output cannot share a DSP macro with a MULTADDALU "
                                           "(output wires overlap).\n");
                    }
                    return false;
                }
            }
        }
    }

    // check for shift out register - there is only one for macro
    if (dsp_data.dsp_soa_reg) {
        if (l.z == BelZ::MULT18X18_0_0_Z || l.z == BelZ::MULT18X18_1_0_Z || l.z == BelZ::MULT9X9_0_0_Z ||
            l.z == BelZ::MULT9X9_0_1_Z || l.z == BelZ::MULT9X9_1_0_Z || l.z == BelZ::MULT9X9_1_1_Z) {
            if (explain_invalid) {
                log_nonfatal_error("It is not possible to place the DSP SOA register on pair 0 of the macro.\n");
            }
            return false;
        }
    }
    // PADD SOREG has the same pair 0 restriction as MULT
    if (dsp_data.dsp_soreg) {
        if (l.z == BelZ::PADD18_0_0_Z || l.z == BelZ::PADD18_1_0_Z || l.z == BelZ::PADD9_0_0_Z ||
            l.z == BelZ::PADD9_0_1_Z || l.z == BelZ::PADD9_1_0_Z || l.z == BelZ::PADD9_1_1_Z) {
            if (explain_invalid) {
                log_nonfatal_error("It is not possible to place the PADD SOREG register on pair 0 of the macro.\n");
            }
            return false;
        }
    }

    if (bel_type.in(id_MULT9X9, id_PADD9)) {
        int pair_z = gwu.get_dsp_paired_9(l.z);
        const CellInfo *adj_dsp9 = ctx->getBoundBelCell(ctx->getBelByLocation(Loc(l.x, l.y, pair_z)));
        if (adj_dsp9 != nullptr) {
            const auto &adj_dsp9_data = fast_cell_info.at(adj_dsp9->flat_index);
            if ((dsp_data.dsp_asign != adj_dsp9_data.dsp_asign) || (dsp_data.dsp_bsign != adj_dsp9_data.dsp_bsign) ||
                (dsp_data.dsp_asel != adj_dsp9_data.dsp_asel) || (dsp_data.dsp_bsel != adj_dsp9_data.dsp_bsel) ||
                (dsp_data.dsp_reset != adj_dsp9_data.dsp_reset) || (dsp_data.dsp_ce != adj_dsp9_data.dsp_ce) ||
                (dsp_data.dsp_clk != adj_dsp9_data.dsp_clk)) {
                if (explain_invalid) {
                    log_nonfatal_error("For 9bit primitives the control signals must be same.\n");
                }
                return false;
            }
        }
    }

    if (bel_type == id_MULT12X12) {
        int pair_z = gwu.get_dsp_paired_12(l.z);
        const CellInfo *adj_dsp12 = ctx->getBoundBelCell(ctx->getBelByLocation(Loc(l.x, l.y, pair_z)));
        if (adj_dsp12 != nullptr) {
            const auto &adj_dsp12_data = fast_cell_info.at(adj_dsp12->flat_index);
            if ((dsp_data.dsp_5a_clk0 != adj_dsp12_data.dsp_5a_clk0) ||
                (dsp_data.dsp_5a_clk1 != adj_dsp12_data.dsp_5a_clk1) ||
                (dsp_data.dsp_5a_ce0 != adj_dsp12_data.dsp_5a_ce0) ||
                (dsp_data.dsp_5a_ce1 != adj_dsp12_data.dsp_5a_ce1) ||
                (dsp_data.dsp_5a_reset0 != adj_dsp12_data.dsp_5a_reset0) ||
                (dsp_data.dsp_5a_reset1 != adj_dsp12_data.dsp_5a_reset1)) {
                if (explain_invalid) {
                    log_nonfatal_error("For MULT12X12 primitives the control signals must be same.\n");
                }
                return false;
            }
        }
    }

    // check for control nets "overflow"
    BelId dsp_bel = ctx->getBelByLocation(Loc(l.x, l.y, BelZ::DSP_Z));
    if (dsp_info.count(dsp_bel)) {
        if (dsp_info.at(dsp_bel).reset.size() > 4) {
            if (explain_invalid) {
                log_nonfatal_error("More than 4 different networks for RESET signals in one DSP are not allowed.\n");
            }
            return false;
        }
    }
    if (dsp_info.count(dsp_macro_bel)) {
        if (dsp_info.at(dsp_macro_bel).ce.size() > 4 || dsp_info.at(dsp_macro_bel).clk.size() > 4) {
            if (explain_invalid) {
                log_nonfatal_error(
                        "More than 4 different networks for CE or CLK signals in one DSP macro are not allowed.\n");
            }
            return false;
        }
    }
    return true;
}

bool GowinImpl::slice_valid(int x, int y, int z) const
{
    auto &bels = fast_logic_cell.at(x, y);
    const CellInfo *lut = bels.at(z * 2);
    const CellInfo *ff = bels.at(z * 2 + 1);
    // There are only 6 ALUs
    const CellInfo *alu = (z < 6) ? bels.at(z + BelZ::ALU0_Z) : nullptr;
    const CellInfo *ramw = bels.at(BelZ::RAMW_Z);

    auto is_not_blocker = [](const CellInfo *ci) { return ci && !ci->type.in(id_BLOCKER_LUT, id_BLOCKER_FF); };

    if (alu && lut && lut->type != id_BLOCKER_LUT) {
        return false;
    }

    if (ramw) {
        // FFs in slices 4 and 5 are not allowed
        // also temporarily disallow FF to be placed near RAM
        if (is_not_blocker(bels.at(0 * 2 + 1)) || is_not_blocker(bels.at(1 * 2 + 1)) ||
            is_not_blocker(bels.at(2 * 2 + 1)) || is_not_blocker(bels.at(3 * 2 + 1)) ||
            is_not_blocker(bels.at(4 * 2 + 1)) || is_not_blocker(bels.at(5 * 2 + 1))) {
            return false;
        }
        if (gwu.has_DFF67()) {
            if (is_not_blocker(bels.at(6 * 2 + 1)) || is_not_blocker(bels.at(7 * 2 + 1))) {
                return false;
            }
        }
        // ALU/LUTs in slices 4, 5, 6, 7 are not allowed
        for (int i = 4; i < 8; ++i) {
            if (is_not_blocker(bels.at(i * 2))) {
                return false;
            }
            if (i < 6 && bels.at(i + BelZ::ALU0_Z)) {
                return false;
            }
        }
    }

    // check for ALU/LUT in the adjacent cell
    int adj_lut_z = (1 - (z & 1) * 2 + z) * 2;
    int adj_alu_z = adj_lut_z / 2 + BelZ::ALU0_Z;
    const CellInfo *adj_lut = bels.at(adj_lut_z);
    const CellInfo *adj_ff = bels.at(adj_lut_z + 1);
    const CellInfo *adj_alu = adj_alu_z < (6 + BelZ::ALU0_Z) ? bels.at(adj_alu_z) : nullptr;

    if ((alu && ((adj_lut && adj_lut->type != id_BLOCKER_LUT) || (adj_ff && !adj_alu))) ||
        (((lut && lut->type != id_BLOCKER_LUT) || (ff && !alu)) && adj_alu)) {
        return false;
    }

    if (ff && ff->type != id_BLOCKER_FF) {
        static std::vector<int> mux_z = {BelZ::MUX20_Z,     BelZ::MUX21_Z,     BelZ::MUX20_Z + 4,  BelZ::MUX23_Z,
                                         BelZ::MUX20_Z + 8, BelZ::MUX21_Z + 8, BelZ::MUX20_Z + 12, BelZ::MUX27_Z};
        const auto &ff_data = fast_cell_info.at(ff->flat_index);
        const NetInfo *src;
        // check implcit LUT(ALU) -> FF connection
        NPNR_ASSERT(!ramw); // XXX shouldn't happen for now
        if (lut || alu) {
            if (lut && lut->type != id_BLOCKER_LUT) {
                src = fast_cell_info.at(lut->flat_index).lut_f;
            } else if (alu) {
                src = fast_cell_info.at(alu->flat_index).alu_sum;
            } else {
                // just a blocker LUT
                src = nullptr;
            }
            if (ff_data.ff_d != src) {
                return false;
            }
        }
        if (adj_ff) {
            if (incompatible_ffs(ff, adj_ff)) {
                return false;
            }

            // CE, LSR and CLK must match
            const auto &adj_ff_data = fast_cell_info.at(adj_ff->flat_index);
            if (adj_ff_data.ff_lsr != ff_data.ff_lsr) {
                return false;
            }
            if (adj_ff_data.ff_clk != ff_data.ff_clk) {
                return false;
            }
            if (adj_ff_data.ff_ce != ff_data.ff_ce) {
                return false;
            }
        }
        // Check whether the current architecture allows 6 and 7 DFFs
        if (z > 3 && gwu.has_DFF67()) {
            // The 4th, 5th, 6th, and 7th DFFs have the same control wires. Let's check this.
            const int adj_top_ff_z = (5 - (z >> 1)) * 4 + 1;
            for (int i = 0; i < 4; i += 2) {
                const CellInfo *adj_top_ff = bels.at(adj_top_ff_z + i);
                if (adj_top_ff) {
                    const auto &adj_top_ff_data = fast_cell_info.at(adj_top_ff->flat_index);
                    if (adj_top_ff_data.ff_lsr != ff_data.ff_lsr) {
                        return false;
                    }
                    if (adj_top_ff_data.ff_clk != ff_data.ff_clk) {
                        return false;
                    }
                    if (adj_top_ff_data.ff_ce != ff_data.ff_ce) {
                        return false;
                    }
                    // It is sufficient to check only one DFF.
                    break;
                }
            }
        }
    }
    return true;
}
/*
    Every HCLK section can be used in one of 3 ways:
        1. As a simple routing path to IOLOGIC FCLK
        2. As a CLKDIV2
        3. As a CLKDIV (potentially fed by the CLKDIV2 in its section)

    Here we validate that the placement of cells fits within these 3 use cases, while ensuring that
    we enforce the constraint that only 1 CLKDIV can be used per HCLK (there is only 1 CLKDIV in each
    HCLK but we pretend there are two because doing so makes it easier to enforce the real constraint
    that HCLK signals don't crisscross between HCLK sections even after "transformation" by a CLKDIV
    or CLKDIV2)
*/
bool GowinImpl::hclk_valid(BelId bel, IdString bel_type) const
{
    if (bel_type == id_CLKDIV2) {
        if (routing_reserved_hclk_sections.count(bel))
            return false;
        auto clkdiv_cell = ctx->getBoundBelCell(gwu.get_clkdiv_for_clkdiv2(bel));
        if (clkdiv_cell && ctx->getBoundBelCell(bel)->cluster != clkdiv_cell->name)
            return false;
        return true;
    } else if (bel_type == id_CLKDIV) {
        BelId clkdiv2_bel = gwu.get_clkdiv2_for_clkdiv(bel);
        if (routing_reserved_hclk_sections.count(clkdiv2_bel)) {
            return false;
        }

        auto other_clkdiv_cell = ctx->getBoundBelCell(gwu.get_other_hclk_clkdiv(bel));
        if (other_clkdiv_cell)
            return false;

        auto clkdiv2_bel_cell = ctx->getBoundBelCell(clkdiv2_bel);
        if (clkdiv2_bel_cell && clkdiv2_bel_cell->cluster != ctx->getBoundBelCell(bel)->name)
            return false;

        if (clkdiv2_bel_cell && chip.str(ctx) == "GW1N-9C") {
            // On the GW1N(R)-9C, it appears that only the 'odd' CLKDIV2 is connected to CLKDIV
            Loc loc = ctx->getBelLocation(bel);
            if (loc.z == BelZ::CLKDIV_0_Z || loc.z == BelZ::CLKDIV_2_Z)
                return false;
        }

        return true;
    }
    return false;
}

// Cluster
bool GowinImpl::getClusterPlacement(ClusterId cluster, BelId root_bel,
                                    std::vector<std::pair<CellInfo *, BelId>> &placement) const
{
    CellInfo *root_ci = getClusterRootCell(cluster);
    if (!root_ci->type.in(id_PADD9, id_MULT9X9, id_PADD18, id_MULT18X18, id_MULTALU18X18, id_MULTALU36X18,
                          id_MULTADDALU18X18, id_ALU54D, id_MULTADDALU12X12, id_MULTALU27X18)) {
        return HimbaechelAPI::getClusterPlacement(cluster, root_bel, placement);
    }

    NPNR_ASSERT(root_bel != BelId());
    if (!isValidBelForCellType(root_ci->type, root_bel)) {
        return false;
    }
    // the chain stays in the row of its root: DSP_ROW of the head selects the row
    if (!dsp_row_ok(root_ci, ctx->getBelLocation(root_bel).y)) {
        return false;
    }

    IdString bel_type = ctx->getBelType(root_bel);
    // non-chain DSP
    if (root_ci->constr_children.size() == 1 && bel_type.in(id_PADD9, id_MULT9X9)) {
        return HimbaechelAPI::getClusterPlacement(cluster, root_bel, placement);
    }

    placement.clear();
    Loc root_loc = ctx->getBelLocation(root_bel);
    placement.emplace_back(root_ci, root_bel);

    Loc mult_loc = root_loc;
    for (auto child : root_ci->constr_children) {
        Loc child_loc;
        child_loc.y = root_loc.y;
        // a PADD18 packed with its MULTADDALU18X18 (PADD_TO_MULT) is placed by its offset inside the macro,
        // it is not a member of a shift/cascade chain
        if (child->type == id_DUMMY_CELL || child->attrs.count(ctx->id("PADD_TO_MULT"))) {
            child_loc.x = mult_loc.x + child->constr_x;
            child_loc.z = mult_loc.z + child->constr_z;
        } else {
            child_loc = gwu.get_dsp_next_in_chain(mult_loc, child->type);
            // a PADD18 with SOREG=1 only exists in pair 1 (slot 1, dsp_valid() rejects pair 0). Its SI comes from SO
            // of the slot before it, so it must not be moved to another slot (that would leave a hole and cut the
            // chain in silicon): reject this root instead, the placer then tries another one.
            if (child->type == id_PADD18 && child->params.count(id_SOREG) &&
                child->params.at(id_SOREG).as_int64() == 1 && gwu.get_dsp_18_idx(child_loc.z) == 0) {
                return false;
            }
            mult_loc = child_loc;
        }

        BelId child_bel = ctx->getBelByLocation(child_loc);
        if (child_bel == BelId() || !isValidBelForCellType(child->type, child_bel))
            return false;
        placement.emplace_back(child, child_bel);
    }
    return true;
}

void GowinImpl::notifyBelChange(BelId bel, CellInfo *cell)
{

    IdString bel_type = ctx->getBelType(bel);
    switch (bel_type.hash()) {
    case ID_LUT4: /* fall-through */
    case ID_DFF:
    case ID_ALU:
    case ID_RAM16SDP4:
    case ID_MUX2_LUT5:
    case ID_MUX2_LUT6:
    case ID_MUX2_LUT7:
    case ID_MUX2_LUT8:
        auto loc = ctx->getBelLocation(bel);
        fast_logic_cell.at(loc.x, loc.y).at(loc.z) = cell;
        return;
    }

    if (cell != nullptr && !is_dsp(cell)) {
        return;
    }
    if (cell == nullptr && dsp_bel2cell.count(bel) == 0) {
        return;
    }

    // trace DSP control networks
    IdString cell_type = id_DUMMY_CELL;
    if (cell != nullptr) {
        cell_type = cell->type;
    }
    Loc loc = ctx->getBelLocation(bel);
    Loc l = loc;
    l.z = gwu.get_dsp(loc.z);
    BelId dsp = ctx->getBelByLocation(l);
    l.z = gwu.get_dsp_macro(loc.z);
    BelId dsp_macro = ctx->getBelByLocation(l);

    if (cell) {
        bool mode9 = cell_type.in(id_PADD9, id_MULT9X9);
        if (mode9) {
            dsp_info[dsp_macro].mode9bit++;
        } else {
            dsp_info[dsp_macro].mode18bit++;
        }

        const auto &dsp_cell_data = fast_cell_info.at(cell->flat_index);
        if (dsp_cell_data.dsp_reset != nullptr) {
            dsp_info[dsp].reset[dsp_cell_data.dsp_reset->name]++;
        }
        if (dsp_cell_data.dsp_ce != nullptr) {
            dsp_info.at(dsp_macro).ce[dsp_cell_data.dsp_ce->name]++;
        }
        if (dsp_cell_data.dsp_clk != nullptr) {
            dsp_info.at(dsp_macro).clk[dsp_cell_data.dsp_clk->name]++;
        }
        dsp_bel2cell[bel] = cell;
    } else {
        bool mode9 = dsp_bel2cell.at(bel)->type.in(id_PADD9, id_MULT9X9);
        if (mode9) {
            dsp_info.at(dsp_macro).mode9bit--;
        } else {
            dsp_info.at(dsp_macro).mode18bit--;
        }

        const auto &dsp_cell_data = fast_cell_info.at(dsp_bel2cell.at(bel)->flat_index);
        // A net no placed cell uses any more leaves the list: the lists give each net its
        // control line by position (adjust_dsp_pin_mapping) and are sized against the
        // four lines a macro or block has, so a stale entry would shift or exhaust them.
        auto forget = [](dict<IdString, int> &nets, IdString net) {
            if (--nets.at(net) == 0) {
                nets.erase(net);
            }
        };
        if (dsp_cell_data.dsp_reset != nullptr) {
            forget(dsp_info.at(dsp).reset, dsp_cell_data.dsp_reset->name);
        }
        if (dsp_cell_data.dsp_ce != nullptr) {
            forget(dsp_info.at(dsp_macro).ce, dsp_cell_data.dsp_ce->name);
        }
        if (dsp_cell_data.dsp_clk != nullptr) {
            forget(dsp_info.at(dsp_macro).clk, dsp_cell_data.dsp_clk->name);
        }
        dsp_bel2cell.erase(bel);
    }
}

void GowinImpl::configurePlacerHeap(PlacerHeapCfg &cfg)
{
    // Use cell groups to enforce a legalisation order
    cfg.cellGroups.emplace_back();
    cfg.cellGroups.back().insert(id_RAM16SDP4);
    cfg.cellGroups.emplace_back();
    cfg.cellGroups.back().insert(id_ALU);

    cfg.placeAllAtOnce = true;

    // Allow HeAP to rip up already legalised clusters (DSP chains) as a last resort
    cfg.chainRipup = true;

    // Treat control and constants like IO buffers, because they have only one possible location
    cfg.ioBufTypes.insert(id_GOWIN_VCC);
    cfg.ioBufTypes.insert(id_GOWIN_GND);
    cfg.ioBufTypes.insert(id_PINCFG);
    cfg.ioBufTypes.insert(id_GSR);
}

void GowinImpl::drawBel(std::vector<GraphicElement> &g, GraphicElement::style_t style, IdString bel_type, Loc loc)
{
    GraphicElement el;
    el.type = GraphicElement::TYPE_BOX;
    el.style = style;
    switch (bel_type.index) {
    case id_LUT4.index:
        el.x1 = loc.x + 0.75;
        el.x2 = el.x1 + 0.08;
        el.y1 = loc.y + 0.1 + 0.1 * (loc.z / 2);
        el.y2 = el.y1 + 0.04;
        g.push_back(el);
        break;
    case id_ALU.index:
        el.x1 = loc.x + 0.75;
        el.x2 = el.x1 + 0.08;
        el.y1 = loc.y + 0.1 + 0.1 * (loc.z - BelZ::ALU0_Z);
        el.y2 = el.y1 + 0.04;
        g.push_back(el);
        break;
    case id_DFF.index:
        el.x1 = loc.x + 0.9;
        el.x2 = el.x1 + 0.02;
        el.y1 = loc.y + 0.1 + 0.1 * (loc.z / 2);
        el.y2 = el.y1 + 0.04;
        g.push_back(el);
        break;
    case id_RAM16SDP4.index:
        el.x1 = loc.x + 0.85;
        el.x2 = el.x1 + 0.01;
        el.y1 = loc.y + 0.1;
        el.y2 = el.y1 + 0.65;
        g.push_back(el);
        break;
    }
}

delay_t GowinImpl::estimateDelay(WireId src, WireId dst) const
{
    int sx, sy, dx, dy;
    tile_xy(ctx->chip_info, src.tile, sx, sy);
    tile_xy(ctx->chip_info, dst.tile, dx, dy);
    int dist_x = std::abs(dx - sx), dist_y = std::abs(dy - sy);
    return delay_c + delay_m * (std::max(dist_x - 4, 0) + std::max(dist_y - 4, 0) +
                                2 * (std::min(dist_x, 4) + std::min(dist_y, 4)));
}

} // namespace

NEXTPNR_NAMESPACE_END
