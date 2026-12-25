# Magic DRC of the SRAM reference GDS for tools/agg_magic_compare.py.
#
# LibreLane 3.1.0rc1 scripts/magic/drc.tcl with the same reader settings, rule
# style and report format, plus one step: with AGG_MAGIC_FLATTEN=1 the top cell
# is flattened, so every SRAM shape is checked as top-level paint. Hierarchical
# Magic DRC only checks macro contents where other paint interacts with them.

crashbackups disable
locking disable
units internal

gds noduplicates true
gds readonly true
gds maskhints true
gds read $::env(CURRENT_GDS)

set report_dir $::env(STEP_DIR)/reports
set drc_rpt_path $report_dir/drc.magic.rpt
set fout [open $drc_rpt_path w]
set oscale [cif scale out]
set cell_name $::env(DESIGN_NAME)
magic::suspendall
puts stdout "\[INFO\] Loading $cell_name\n"
flush stdout
load $cell_name

if { $::env(AGG_MAGIC_FLATTEN) } {
    set flat_name ${cell_name}_flat
    flatten $flat_name
    load $flat_name
    set children [cellname list children $flat_name]
    puts stdout "\[INFO\] Flattened $cell_name into $flat_name, subcells left: [llength $children]"
    if { [llength $children] != 0 } {
        error "flattened cell still has subcells: $children"
    }
}

select top cell
drc euclidean on
drc style drc(full)
drc check
set drcresult [drc listall why]

set count 0
puts $fout "$cell_name"
puts $fout "----------------------------------------"
foreach {errtype coordlist} $drcresult {
    puts $fout $errtype
    puts $fout "----------------------------------------"
    foreach coord $coordlist {
        set bllx [expr {$oscale * [lindex $coord 0]}]
        set blly [expr {$oscale * [lindex $coord 1]}]
        set burx [expr {$oscale * [lindex $coord 2]}]
        set bury [expr {$oscale * [lindex $coord 3]}]
        set coords [format " %.3fum %.3fum %.3fum %.3fum" $bllx $blly $burx $bury]
        puts $fout "$coords"
        set count [expr {$count + 1} ]
    }
    puts $fout "----------------------------------------"
}

puts $fout "\[INFO\] COUNT: $count"
puts $fout "\[INFO\] Should be divided by 3 or 4"
puts $fout ""
close $fout

puts stdout "\[INFO\] COUNT: $count"
puts stdout "\[INFO\] DRC Checking DONE ($drc_rpt_path)"
flush stdout
