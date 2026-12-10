# Read-only live board telemetry. No source writes or virtual tests.
load_package insystem_source_probe
load_package jtag
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  set idx -1
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] eq "GAME"} {set idx [lindex $inst 0]}
  }
  if {$idx<0} {continue}
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  set start [clock milliseconds]; set last -1; set emitted 0; set active_seen 0
  puts "WATCH_START [clock format [clock seconds] -format {%Y-%m-%dT%H:%M:%S%z}]";flush stdout
  while {[clock milliseconds]-$start<120000} {
   set a [read_probe_data -instance_index $idx]
   set b [read_probe_data -instance_index $idx]
   if {$a ne $b} {after 5;continue}
   set v 0;foreach bit [split $b ""] {set v [expr {($v<<1)|$bit}]}
   set elapsed [expr {[clock milliseconds]-$start}]
   set state [expr {$v&15}]
   if {$v!=$last || $elapsed-$emitted>=200} {
    set line [format "t_ms=%d GAME=0x%08X" $elapsed $v]
    foreach {name shift mask} {state 0 15 choice 4 7 pending 7 7 options 10 7 branches 13 7 card 16 7 near 19 1 centered 20 1 good 21 1 stopped 22 1 fault 23 1 enabled 24 1 armed 25 1 card_armed 26 1 wait_before_approach 27 1 saw_bar 28 1 left_old_line 29 1 centered_frames 30 3} {
     append line " $name=[expr {($v>>$shift)&$mask}]"
    }
    puts $line;flush stdout;set last $v;set emitted $elapsed
   }
   if {$state>=1 && $state<=3} {set active_seen 1}
   if {$active_seen && $state==6} {puts "WATCH_END FAIL_AFTER_ACTIVE";flush stdout;break}
   after 20
  }
  end_insystem_source_probe
  set found 1
 }
}
if {!$found} {error "GAME probe not found"}
