# Invoke the stock repair_design.tcl at the same point as the placement
# probe. Replace only its no-argument remove_buffers operation. Trace reset
# and, if enabled at staging, the eight address and eight write data bits
# plus bus_valid. Stop at every cell except buffers and inverters. Never
# remove inverters, logic, sequential cells, named pin drivers or clocks.
proc agg_reset_buffers {block} {
    set port [$block findBTerm rst_n]
    if {$port eq "NULL"} { error "Missing reset port rst_n" }
    set pending [list [$port getNet]]
    if {[info exists ::agg_rebuild_host] && $::agg_rebuild_host} {
        set roots [dict create]
        foreach net [$block getNets] {
            set name [string map [list "\\" ""] [$net getName]]
            if {$name ne "bus_valid" && ![regexp {^(a|bus_wdata)\[[0-7]\]$} $name]} { continue }
            if {[dict exists $roots $name] || [$net getSigType] ne "SIGNAL"} {
                error "Invalid host root $name"
            }
            dict set roots $name $net
        }
        if {[dict size $roots] != 17} { error "Expected 17 host signal roots" }
        lappend pending {*}[dict values $roots]
    }
    set seen [dict create]
    set selected {}
    while {[llength $pending]} {
        set net [lindex $pending end]
        set pending [lrange $pending 0 end-1]
        if {$net eq "NULL" || [$net getSigType] ne "SIGNAL"} { error "Unexpected buffer tree net" }
        if {[dict exists $seen [$net getName]]} { continue }
        dict set seen [$net getName] 1
        foreach pin [$net getITerms] {
            set term [$pin getMTerm]
            if {[$term getName] ne "A"} { continue }
            set inst [$pin getInst]
            set cell [[$inst getMaster] getName]
            if {![regexp {^sg13cmos5l_(buf|inv)_[0-9]+$} $cell -> kind]} { continue }
            if {$kind eq "buf"} {
                if {![regexp {^_[0-9]+_$} [$inst getName]] || [$inst isFixed] || [$inst isDoNotTouch]} {
                    error "Refusing to rebuild protected driver [$inst getName]"
                }
                lappend selected [$inst getName]
            }
            foreach other [$inst getITerms] {
                if {[[$other getMTerm] getIoType] eq "OUTPUT"} {
                    lappend pending [$other getNet]
                }
            }
        }
    }
    return [lsort -unique $selected]
}

# Only the local SRAM profile stages this hook in the isolated run.
set agg_local_path [file join [file dirname [info script]] agg_local_sram.tcl]
if {[file exists $agg_local_path]} { source $agg_local_path }
set agg_reset_done 0
rename remove_buffers agg_remove_selected
proc remove_buffers {} {
    set block [ord::get_db_block]
    if {[llength [info commands agg_local_sram]]} { agg_local_sram $block }
    set names [agg_reset_buffers $block]
    # An empty argument list would remove ALL buffers. Reject wildcard names
    # too: the OpenROAD command passes its arguments through get_cells.
    if {![llength $names]} { error "No synthesized reset buffers found" }
    foreach name $names {
        if {![regexp {^[A-Za-z0-9_]+$} $name]} { error "Unexpected buffer name: $name" }
    }
    set out [open [file join $::env(STEP_DIR) reset_buffers.txt] w]
    puts $out [join $names "\n"]
    close $out
    puts "Rebuilding [llength $names] selected non-inverting buffers after placement"
    agg_remove_selected {*}$names
    foreach name $names {
        if {[$block findInst $name] ne "NULL"} { error "Buffer $name was not removed" }
    }
    set ::agg_reset_done 1
}
source $::env(SCRIPTS_DIR)/openroad/repair_design.tcl
if {!$agg_reset_done} { error "Post-placement reset rebuild did not run" }
