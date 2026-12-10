# Read-only FPGA timestamps. No start, release or motor control writes.
load_package insystem_source_probe
load_package jtag
proc number {bits} {set v 0;foreach b [split $bits ""] {set v [expr {($v<<1)|$b}]};return $v}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] ne "LAT0"} {continue}
   set idx [lindex $inst 0]
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   set stable 0
   for {set i 0} {$i<30} {incr i} {
    set a [read_probe_data -instance_index $idx];set b [read_probe_data -instance_index $idx]
    if {$a eq $b} {set stable 1;break}
   }
   end_insystem_source_probe
   if {!$stable} {error "LAT0 changing; wait for stop packet completion"}
   set v [number $b]
   set last [expr {($v>>96)&0xffffffff}];set worst [expr {($v>>64)&0xffffffff}]
   set elapsed [expr {($v>>32)&0xffffffff}];set count [expr {($v>>24)&255}]
   set flags [expr {($v>>16)&255}];set source [expr {($v>>8)&255}]
   puts "STOP_LATENCY coherent=1 clock_hz=50000000"
   puts "samples=$count valid=[expr {$flags&1}] pending=[expr {($flags>>1)&1}] timeout=[expr {($flags>>2)&1}] armed=[expr {($flags>>3)&1}] source=$source (1=KEY1,2=decoded_IR1,3=both)"
   puts [format "last_cycles=%d last_ms=%.6f worst_cycles=%d worst_ms=%.6f" $last [expr {$last/50000.0}] $worst [expr {$worst/50000.0}]]
   if {($flags&7)==1 && $count>=3} {
    puts "THREE_TRIALS threshold_50ms=[expr {$worst<=2500000}] goal_30ms=[expr {$worst<=1500000}]"
   } else {puts "NOT_YET_THREE_VALID_COMPLETED_TRIALS_OR_TIMEOUT"}
   set found 1
  }
 }
}
if {!$found} {error "LAT0 missing; firmware46 required"}
