# Focused OpenSTA replay inside the same LibreLane image after STAPostPNR.
# RUN is the absolute runs/wokwi directory. PDK_ROOT and PDK match ihp.sh.
# Read-only: use the emitted SDC and nominal extracted SPEF, never estimates.
set run $::env(RUN)
set lib [file join $::env(PDK_ROOT) $::env(PDK) libs.ref]
set corner $::env(CORNER)
switch -- $corner {
    nom_slow_1p08V_125C { set sram slow_1p08V_125C }
    nom_fast_1p32V_m40C { set sram fast_1p32V_m55C }
    nom_typ_1p20V_25C   { set sram typ_1p20V_25C }
    default { error "Unexpected corner $corner" }
}
proc unique_file {pattern} {
    set paths [glob $pattern]
    if {[llength $paths] != 1} { error "Ambiguous STA input $pattern" }
    return [lindex $paths 0]
}
set cells [string range $corner 4 end]
set_cmd_units -time ns -capacitance pF -current mA -voltage V -resistance kOhm -distance um
define_corners $corner
read_liberty -corner $corner $lib/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_${cells}.lib
read_liberty -corner $corner $lib/sg13cmos5l_sram/lib/RM_IHPSG13_1P_256x16_c2_bm_bist_${sram}.lib
read_verilog [unique_file $run/*-openroad-fillinsertion/tt_um_safwankamal_agg.nl.v]
link_design tt_um_safwankamal_agg
read_sdc [unique_file $run/*-openroad-stapostpnr/$corner/resolved.sdc]
read_spef [unique_file $run/*-openroad-rcx/nom/tt_um_safwankamal_agg.nom.spef]
report_worst_slack -max -digits 6
report_worst_slack -min -digits 6
report_check_types -max_slew -max_capacitance -max_fanout -violators -digits 6
foreach {p bit} {1 5 1 6 1 12 1 13 1 14 1 15 3 3 3 5 3 8 3 10 3 11 3 12 3 14} {
    set name [format {port[%d].store.macro/A_DIN[%d]} $p $bit]
    set pin [get_pins $name]
    if {[llength $pin] != 1} { error "Missing or ambiguous $name" }
    report_slews -digits 6 $pin
    report_checks -to $pin -path_delay min_max -format end -digits 6
}
