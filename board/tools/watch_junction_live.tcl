# Real-board telemetry; writes only the existing CCTL camera-snapshot request.
# Never writes a motion-control source or sends a motor command.
load_package insystem_source_probe
load_package jtag
proc word {idx} {
 for {set n 0} {$n<8} {incr n} {
  set a [read_probe_data -instance_index $idx]
  set b [read_probe_data -instance_index $idx]
  if {$a eq $b} {
   set v 0;foreach bit [split $b ""] {set v [expr {($v<<1)|$bit}]}
   return $v
  }
 }
 return -1
}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  array unset ids
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   set ids([lindex $inst 3]) [lindex $inst 0]
  }
  if {![info exists ids(GAME)] || ![info exists ids(JUNC)]} {continue}
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  if {[info exists ids(BRD0)]} {puts [format "BRD0=0x%08X" [word $ids(BRD0)]]}
  set start [clock milliseconds];set active_seen 0;set turn_seen 0;set follow_since -1
  set approach_since -1;set capture_requested 0
  set lastg -1;set lastj -1;set emitted -1000
  puts "WATCH_START [clock format [clock seconds] -format {%Y-%m-%dT%H:%M:%S%z}]";flush stdout
  while {[clock milliseconds]-$start<120000} {
   set j1 [word $ids(JUNC)];set g [word $ids(GAME)];set j2 [word $ids(JUNC)]
   if {$g<0 || $j1<0 || $j2<0} {after 5;continue}
   set elapsed [expr {[clock milliseconds]-$start}];set state [expr {$g&15}]
   if {$g!=$lastg || $j2!=$lastj || $elapsed-$emitted>=200} {
    set line [format "t_ms=%d GAME=0x%08X JUNC=0x%08X same_vision_frame=%d" $elapsed $g $j2 [expr {$j1==$j2}]]
    foreach {name shift mask} {state 0 15 choice 4 7 pending 7 7 options 10 7 branches 13 7 card 16 7 near 19 1 centered 20 1 good 21 1 stopped 22 1 fault 23 1 enabled 24 1 armed 25 1 card_armed 26 1 wait_before_approach 27 1 saw_bar 28 1 left_old_line 29 1 centered_frames 30 3} {
     append line " $name=[expr {($g>>$shift)&$mask}]"
    }
    append line [format " vision_seq=%d transverse_near=%d published_near=%d fork_mask=0x%06X fork_near_band=0x%X" [expr {($j2>>26)&63}] [expr {($j2>>25)&1}] [expr {($j2>>24)&1}] [expr {$j2&0xffffff}] [expr {($j2>>20)&15}]]
    puts $line;flush stdout;set lastg $g;set lastj $j2;set emitted $elapsed
   }
   if {$state>=1 && $state<=3} {set active_seen 1}
   if {$state==2 && $approach_since<0} {set approach_since $elapsed}
   if {!$capture_requested && $state==2 && [info exists ids(CCTL)] &&
       (($g>>19)&1 || $elapsed-$approach_since>=350)} {
    set req [string index [read_source_data -instance_index $ids(CCTL)] end]
    set new [expr {$req eq "1" ? 0 : 1}]
    write_source_data -instance_index $ids(CCTL) -value $new
    set capture_requested 1
    puts "CAPTURE_REQUEST t_ms=$elapsed approach_ms=[expr {$elapsed-$approach_since}] request=$new";flush stdout
   }
   if {$state==3} {set turn_seen 1}
   if {$turn_seen && $state==1} {
    if {$follow_since<0} {set follow_since $elapsed}
    if {$elapsed-$follow_since>=1000} {puts "WATCH_END TURN_THEN_FOLLOW_1S";break}
   } else {set follow_since -1}
   if {$active_seen && $state==6} {puts "WATCH_END FAIL_AFTER_ACTIVE";break}
   after 20
  }
  flush stdout;end_insystem_source_probe;set found 1
 }
}
if {!$found} {error "GAME/JUNC probes missing; V32 required"}
