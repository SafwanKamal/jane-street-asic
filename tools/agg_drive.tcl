# Improve drive on long setup paths *after* stock setup repair. The default
# LEF capacitance estimate for M2-M4 missed several ns of routed delay in
# agg8. Use a pessimistic estimate just to select cells. Never change SDC,
# the PDK files, the clock network, or the RC used for hold or extracted STA.
proc agg_drive {dir} {
    set original [dict create]
    foreach layer [get_layers -type ROUTING] {
        set metal [$layer getName]
        if {$metal ni {Metal2 Metal3 Metal4}} { continue }
        lassign [est::dblayer_wire_rc $layer] r c
        set r [expr {$r * [sta::unit_scale distance] / [sta::unit_scale resistance]}]
        set c [expr {$c * [sta::unit_scale distance] / [sta::unit_scale capacitance]}]
        dict set original $metal [list $r $c]
        foreach corner [lln::get_corner_names] {
            set_layer_rc -layer $metal -corner $corner -resistance $r -capacitance [expr {2.15 * $c}]
        }
    }
    if {[dict size $original] != 3} { error "Expected three aggregator routing layers" }
    estimate_parasitics -global_routing
    set changes [open [file join $dir drive_changes.txt] w]
    for {set pass 1} {$pass <= 4} {incr pass} {
        # Each endpoint may have a different limiting start after a size change.
        report_worst_slack -max
        set path_file [file join $dir drive_paths.rpt]
        report_checks -path_delay max -group_path_count 2000 -slack_max 6.0 -fields {capacitance slew} -digits 5 > $path_file
        set stream [open $path_file]
        set sizes [dict create]
        set matched 0
        while {[gets $stream line] >= 0} {
            # Cap (pF), slew, incremental delay, arrival, edge, instance/pin, cell.
            if {![regexp {^\s*([0-9.]+)\s+[0-9.]+\s+[0-9.]+\s+[0-9.]+ [v^] ([a-zA-Z0-9_]+)/[XY] \(sg13cmos5l_(buf|inv|nand2|nand2b|nor2|nor2b|nor3|nor4)_([124])\)} $line -> cap inst family strength]} { continue }
            incr matched
            if {[string match clk* $inst] || $cap < 0.017} { continue }
            set target 2
            if {$family in {buf inv}} { set target [expr {$cap >= 0.060 ? 8 : 4}] }
            if {$strength < $target} { dict set sizes $inst sg13cmos5l_${family}_$target }
        }
        close $stream
        if {!$matched && $pass == 1} { error "No matching setup path cells in $path_file" }
        puts "Aggregator drive pass $pass: [dict size $sizes] larger cells"
        if {![dict size $sizes]} { break }
        dict for {name master} $sizes {
            set inst [[ord::get_db_block] findInst $name]
            set old [[$inst getMaster] getName]
            if {[$inst isFixed] || [$inst isDoNotTouch]} { continue }
            replace_cell $name $master
            puts $changes "$pass $name $old $master"
        }
    }
    close $changes
    report_worst_slack -max
    dict for {metal rc} $original {
        lassign $rc r c
        foreach corner [lln::get_corner_names] {
            set_layer_rc -layer $metal -corner $corner -resistance $r -capacitance $c
        }
    }
    estimate_parasitics -global_routing
}

# A hold driver behind an SRAM must route around it. Protect all such
# exclusive DIN nets, not just the previous run's three slowest routes.
proc agg_din_repeaters {} {
    set block [ord::get_db_block]
    if {[$block getDbUnitsPerMicron] != 1000} { error "Unexpected DBU" }
    for {set p 0} {$p < 6} {incr p} {
        set macro [$block findInst [format {port\[%d\].store.macro} $p]]
        if {$macro eq "NULL"} { set macro [$block findInst [format {port[%d].store.macro} $p]] }
        set box [$macro getBBox]
        set bottom [expr {$p % 2}]
        if {[$macro getOrient] ne ($bottom ? "MX" : "R0")} { error "Unexpected SRAM orientation" }
        for {set bit 0} {$bit < 16} {incr bit} {
            set pin [$macro findITerm [format {A_DIN[%d]} $bit]]
            set net [$pin getNet]
            set driver [$net getFirstOutput]
            if {$driver eq "NULL"} { error "Undriven DIN on port $p" }
            if {[[[$driver getInst] getMaster] getName] ne "sg13cmos5l_dlygate4sd3_1"} { continue }
            lassign [[$driver getInst] getLocation] dx dy
            if {$bottom ? $dy > [$box yMin] : $dy < [$box yMax]} { continue }
            if {[llength [$net getITerms]] != 2 || [llength [$net getBTerms]]} { error "Shared DIN $p:$bit" }
            set x [expr {($bit < 8 ? [$box xMin]-18000 : [$box xMax]+14000)/1000.0}]
            set y [expr {([$box yMin]+[$box yMax])/2000.0 + (($bit%8)-3.5)*7.56}]
            agg_din_split $block $p $bit $pin $net $driver $x $y
        }
    }
}
proc agg_din_split {block p bit pin net driver x y} {
        set old [[$driver getInst] getName]
        # The resizer's incremental parasitics are stale after the sizing
        # passes. Edit the database directly before the stock full reroute;
        # do not ask insert_buffer to do incremental RC updates here.
        set name agg_din${p}_$bit
        set wire agg_din${p}_net_$bit
        if {[$block findInst $name] ne "NULL" || [$block findNet $wire] ne "NULL"} {
            error "Duplicate DIN repeater $bit"
        }
        place_inst -name $name -cell sg13cmos5l_buf_4 -location [list $x $y]
        set buf [$block findInst $name]
        set split [odb::dbNet_create $block $wire]
        $driver disconnect
        $driver connect $split
        [$buf findITerm A] connect $split
        [$buf findITerm X] connect $net
        if {[[[[$pin getNet] getFirstOutput] getInst] getName] ne $name ||
            [[[[$split getFirstOutput] getInst] getMaster] getName] ne "sg13cmos5l_dlygate4sd3_1" ||
            [llength [$split getITerms]] != 2 || [llength [$net getITerms]] != 2} {
            error "Unexpected repeater connectivity on port 3 DIN $bit"
        }
        puts "Aggregator DIN port $p bit $bit: $old -> [$buf getName] at [$buf getLocation]"
}
