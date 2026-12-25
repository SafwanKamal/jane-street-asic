# For the STOP_RX right4 checkpoint only. Run after sizing, before the stock
# legalization and reroute. Check every endpoint, including antenna diodes.
proc agg17_branch {name netname driver loads move x y} {
    set block [ord::get_db_block]
    set net [$block findNet $netname]
    set tag agg17_${name}
    if {$net eq "NULL" || [$net getSigType] ne "SIGNAL" || [llength [$net getBTerms]] ||
        [$block findInst $tag] ne "NULL" || [$block findNet ${tag}_out] ne "NULL"} {
        error "Unexpected net or ECO collision: $netname"
    }
    set pins [dict create]
    foreach pin [$net getITerms] {
        dict set pins "[[$pin getInst] getName]/[[$pin getMTerm] getName]" $pin
    }
    if {[lsort [dict keys $pins]] ne [lsort [linsert $loads 0 $driver]] ||
        [$net getFirstOutput] ne [dict get $pins $driver]} {error "Changed connectivity on $netname: [dict keys $pins]"}
    place_inst -name $tag -cell sg13cmos5l_buf_8 -location [list $x $y]
    set buf [$block findInst $tag]
    set dst [odb::dbNet_create $block ${tag}_out]
    [$buf findITerm A] connect $net
    [$buf findITerm X] connect $dst
    foreach key $move {
        if {$key ni $loads} {error "Invalid sink $key"}
        set pin [dict get $pins $key]
        $pin disconnect
        $pin connect $dst
    }
    if {[llength [$net getITerms]] != [llength $loads]+2-[llength $move] ||
        [llength [$dst getITerms]] != [llength $move]+1 ||
        [$dst getFirstOutput] ne [$buf findITerm X]} {error "Split failed: $tag"}
    puts "AGG17 ECO $netname $driver -> $tag at [$buf getLocation] -> $move"
}
local_branch local0 {_11473_} _35085_/Y {ANTENNA_8/A _35088_/A2} {ANTENNA_8/A _35088_/A2} 884640 264600 FS
local_branch local1 {_22150_} _48625_/Y {_48626_/A _53568_/A} {_48626_/A _53568_/A} 1107840 419580 N
local_branch local2 {net11469} wire11470/X {wire145/A} {wire145/A} 915840 483840 FS
local_branch local3 {net11752} wire11753/X {_40972_/A _41163_/A1 _41171_/A} {_40972_/A _41163_/A1 _41171_/A} 1082880 487620 N
local_branch local4 {net288} fanout288/X {ANTENNA_18/A ANTENNA_19/A _35127_/A1 _36204_/A _38821_/A _38956_/A1 _39415_/A1 _39662_/A1 _58993_/C _65462_/B} {ANTENNA_18/A ANTENNA_19/A _35127_/A1 _39662_/A1} 672000 291060 N
