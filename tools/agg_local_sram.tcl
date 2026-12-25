# Place just the 16 read-data and 8 address buffers per SRAM on legal
# sites along the pin face. Coordinates are DBU for the 8x4 staggered layout.
# Do this before repair_design sees the loads, not after repeater insertion.
proc agg_local_sram {block} {
    if {[$block getDbUnitsPerMicron] != 1000} { error "Unexpected SRAM placement units" }
    set sites [dict create]
    set drivers [dict create]
    foreach inst [$block getInsts] {
        set name [string map [list "\\" ""] [$inst getName]]
        if {[regexp {^port\[([0-5])\]\.store\.macro$} $name -> port]} {
            set box [$inst getBBox]
            set x [$box xMin]
            set y [$box yMin]
            if {[$box xMax] - $x != 236800 || [$box yMax] - $y != 118780 ||
                $y != ($port % 2 ? 86000 : 505000) || [$inst getOrient] ne ($port % 2 ? "MX" : "R0")} {
                error "Unexpected pin face on $name"
            }
            dict set sites $port $x
        } elseif {[regexp {^port\[([0-5])\]\.store\.local_(dout|addr)\[([0-9]+)\]\.driver$} $name -> port kind bit]} {
            if {[[$inst getMaster] getName] ne "sg13cmos5l_buf_4"} { error "Unexpected local cell $name" }
            dict set drivers $port,$kind,$bit $inst
        }
    }
    if {[dict size $sites] != 6 || [dict size $drivers] != 144} {
        error "Expected six SRAMs and 144 local drivers, found [dict size $sites] and [dict size $drivers]"
    }
    dict for {port left} $sites {
        foreach {kind count} {dout 16 addr 8} {
            # The data pins are two sets of eight at 11.24 um pitch. The
            # address pins are clustered between them; spread the 3.84 um
            # cells on a second row. Both selected rows have R0 orientation.
            set y [expr {$port % 2 ? 215460 : 487620}]
            if {$kind eq "addr"} { set y [expr {$y + ($port % 2 ? 7560 : -7560)}] }
            for {set bit 0} {$bit < $count} {incr bit} {
                set inst [dict get $drivers $port,$kind,$bit]
                if {$kind eq "dout"} {
                    set offset [expr {($bit < 8 ? 10750 : 147370) + 11240 * ($bit % 8)}]
                } else {
                    set offset [expr {131840 - 4800 * $bit}]
                }
                set x [expr {round(($left + $offset - 1920) / 480.0) * 480}]
                $inst setOrient R0
                $inst setLocation $x $y
                $inst setPlacementStatus FIRM
            }
        }
    }
    puts "Placed [dict size $drivers] local SRAM buffers on six pin faces"
    estimate_parasitics -placement
}
