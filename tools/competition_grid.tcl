# pdngen runs before stripe extension. Check actual connectivity again
# without a waiver and export an independent top-level pin view.
read_db [lindex [glob runs/wokwi/final/odb/*.odb] 0]
check_power_grid -net VPWR
check_power_grid -net VGND
write_abstract_lef grid.lef
