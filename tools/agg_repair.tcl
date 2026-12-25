# Run both stock timing passes first. Changing estimated RC between them
# invalidates OpenROAD's incremental hold-repair state. The final placement
# and routing passes must see the corrected cell sizes.
source [file join [file dirname [info script]] agg_drive.tcl]
set agg_sized 0
rename repair_timing agg_stock_repair_timing
proc repair_timing {args} {
    set result [agg_stock_repair_timing {*}$args]
    if {"-hold" in $args} {
        if {$::env(GRT_RESIZER_FIX_HOLD_FIRST)} { error "Expected setup before hold" }
        agg_drive $::env(STEP_DIR)
        report_worst_slack -min
        # RC is restored. Insert the DIN repeaters before the stock
        # legalization and full global reroute, not on the routed database.
        agg_din_repeaters
        set ::agg_sized 1
    }
    return $result
}
source $::env(SCRIPTS_DIR)/openroad/rsz_timing_postgrt.tcl
if {!$agg_sized} { error "Missing post-GRT drive correction" }
