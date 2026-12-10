# Read-only GAME mission probe. Run with quartus_stp -t board/tools/read_mission.tcl.
load_package insystem_source_probe
load_package jtag
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] ne "GAME"} {continue}
   set idx [lindex $inst 0]
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   set stable 0
   for {set n 0} {$n<20} {incr n} {
    set a [read_probe_data -instance_index $idx]
    after 10
    set b [read_probe_data -instance_index $idx]
    if {$a eq $b} {set stable 1;break}
   }
   end_insystem_source_probe
   if {!$stable} {error "GAME changed during all read pairs; retry while stationary"}
   set value 0
   foreach bit [split $b ""] {set value [expr {($value << 1) | $bit}]}
   puts [format "GAME=0x%08X stable=1" $value]
   foreach {name shift mask} {state 0 15 choice 4 7 pending 7 7 options 10 7 branches 13 7 card 16 7 near 19 1 centered 20 1 good 21 1 stopped 22 1 fault 23 1 enabled 24 1 armed 25 1 card_armed 26 1 wait_before_approach 27 1 saw_bar 28 1 left_old_line 29 1 centered_frames 30 3} {
    puts "$name=[expr {($value >> $shift) & $mask}]"
   }
   set found 1
  }
 }
}
if {!$found} {error "No GAME probe found; V29 SOF is required"}
