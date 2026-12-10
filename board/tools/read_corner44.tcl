# Firmware44 read-only ordinary corner diagnostics. Never writes motor control.
load_package insystem_source_probe
load_package jtag
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] ne "CRNR"} {continue}
   set idx [lindex $inst 0]
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   set stable 0
   for {set n 0} {$n<20} {incr n} {
    set a [read_probe_data -instance_index $idx]
    set b [read_probe_data -instance_index $idx]
    if {$a eq $b} {set stable 1;break}
   }
   end_insystem_source_probe
   if {!$stable} {error "CRNR changing; retry"}
   set v 0;foreach bit [split $b ""] {set v [expr {($v<<1)|$bit}]}
   puts [format "CRNR=0x%08X stable_pair=1" $v]
   foreach {name shift mask} {active 0 1 locked 1 1 rightward 2 1 phase 3 3 trim 5 1 left_old 6 1 safe 7 1 rows 8 7 junction 11 7 outgoing_line 14 1 capture 15 1 inhibited 16 1 stopped 17 1 card_driving 18 1 frame_good 19 1 reacquire 20 3 sequence_bad 22 1 search_hold 23 1 frame_low8 24 255} {
    puts "$name=[expr {($v>>$shift)&$mask}]"
   }
   set found 1
  }
 }
}
if {!$found} {error "CRNR missing: firmware44 required"}
