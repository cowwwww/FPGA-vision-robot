# Observe up to three new valid physical stop trials. Never starts the robot.
load_package insystem_source_probe
load_package jtag
proc number {bits} {set v 0;foreach b [split $bits ""] {set v [expr {($v<<1)|$b}]};return $v}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] ne "LAT0"} {continue}
   set idx [lindex $inst 0];set found 1
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   puts "READY: no motor control writes; press KEY3 to clear, then start/stop three times";flush stdout
   set start [clock milliseconds];set previous -1
   while {[clock milliseconds]-$start<180000} {
    set a [read_probe_data -instance_index $idx];set b [read_probe_data -instance_index $idx]
    if {$a ne $b} {after 20;continue}
    set v [number $b];set count [expr {($v>>24)&255}];set flags [expr {($v>>16)&255}]
    if {$flags&4} {puts "FAIL timeout=1: no complete zero packet within200ms";flush stdout;break}
    if {$count!=$previous} {
     set previous $count;set last [expr {($v>>96)&0xffffffff}];set worst [expr {($v>>64)&0xffffffff}]
     puts [format "TRIAL samples=%d source=%d last_cycles=%d last_ms=%.6f worst_ms=%.6f valid=%d pending=%d" $count [expr {($v>>8)&255}] $last [expr {$last/50000.0}] [expr {$worst/50000.0}] [expr {$flags&1}] [expr {($flags>>1)&1}]];flush stdout
     if {$count>=3 && ($flags&7)==1} {puts "THREE_VALID_TRIALS_CAPTURED";flush stdout;break}
    }
    after 100
   }
   end_insystem_source_probe
  }
 }
}
if {!$found} {error "Firmware46 LAT0 missing"}
