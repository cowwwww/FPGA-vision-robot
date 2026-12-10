# V33 real-board observations. The only source write requests a camera snapshot.
# No motor, switch, key or motion-control command is sent.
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
  set ready 1
  foreach id {GAME GARM GDRV BRD0} {if {![info exists ids($id)]} {set ready 0}}
  if {!$ready} {continue}
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  set b [word $ids(BRD0)];puts [format "BRD0=0x%08X" $b]
  set start [clock milliseconds];set active_seen 0;set turn_seen 0;set follow_since -1
  set approach_since -1;set capture_requested 0
  set lastg -1;set lasta -1;set lastd -1;set emitted -1000
  puts "WATCH_START [clock format [clock seconds] -format {%Y-%m-%dT%H:%M:%S%z}]";flush stdout
  while {[clock milliseconds]-$start<120000} {
   set a1 [word $ids(GARM)];set g [word $ids(GAME)];set d [word $ids(GDRV)];set a [word $ids(GARM)]
   if {$g<0 || $a1<0 || $a<0 || $d<0} {after 5;continue}
   set elapsed [expr {[clock milliseconds]-$start}];set state [expr {$g&15}]
   if {$g!=$lastg || $a!=$lasta || $d!=$lastd || $elapsed-$emitted>=200} {
    set line [format "t_ms=%d GAME=0x%08X GDRV=0x%08X same_vision_frame=%d" $elapsed $g $d [expr {$a1==$a}]]
    append line " GARM=$a"
    foreach {name shift mask} {state 0 15 choice 4 7 pending 7 7 options 10 7 branches 13 7 card 16 7 near 19 1 centered 20 1 good 21 1 stopped 22 1 fault 23 1 enabled 24 1 armed 25 1 card_armed 26 1 centered_frames 30 3} {
     append line " $name=[expr {($g>>$shift)&$mask}]"
    }
    foreach {name shift mask} {failure 29 7 phase 27 3 proven 26 1 selected_epoch 18 255 steering_right 17 1 arc_bucket 14 7 age_ms 2 4095 pivot_right 1 1 active 0 1} {
     append line " $name=[expr {($d>>$shift)&$mask}]"
    }
    foreach {name shift mask} {frame 0 65535 epoch 16 255 validLR 24 3 uniqueLR 26 3 alignedLR 28 3 seeded 30 1 freshfork 31 1 left_far_x 32 511 left_far_y 41 255 left_near_x 49 511 left_near_y 58 255 right_far_x 66 511 right_far_y 75 255 right_near_x 83 511 right_near_y 92 255 stem_x 100 511 merge_y 109 255} {
     append line " $name=[expr {($a>>$shift)&$mask}]"
    }
    puts $line;flush stdout;set lastg $g;set lasta $a;set lastd $d;set emitted $elapsed
   }
   if {[info exists ids(ODOM)] && [info exists ids(OSTA)]} {
    set ov1 [word $ids(ODOM)];set os [word $ids(OSTA)];set ov [word $ids(ODOM)]
    if {$ov1>=0 && $os>=0 && $ov==$ov1} {
     puts "VO t_ms=$elapsed packed=$ov stats=$os"
     flush stdout
    }
   }
   if {$state>=1 && $state<=3} {set active_seen 1}
   if {($state==2 || $state==3) && $approach_since<0} {set approach_since $elapsed}
   if {!$capture_requested && ($state==2 || $state==3) && [info exists ids(CCTL)] && $elapsed-$approach_since>=100} {
    set req [string index [read_source_data -instance_index $ids(CCTL)] end]
    set new [expr {$req eq "1" ? 0 : 1}]
    write_source_data -instance_index $ids(CCTL) -value $new
    set capture_requested 1
    puts "CAPTURE_REQUEST t_ms=$elapsed guided_ms=[expr {$elapsed-$approach_since}] request=$new";flush stdout
   }
   if {$state==3} {set turn_seen 1}
   if {$turn_seen && $state==1} {
    if {$follow_since<0} {set follow_since $elapsed}
    if {$elapsed-$follow_since>=1000} {puts "WATCH_END TURN_THEN_FOLLOW_1S";break}
   } else {set follow_since -1}
   if {$active_seen && (($g>>22)&1)} {puts "WATCH_END physical_stop";break}
   if {$active_seen && ($state==6 || $state==5)} {puts "WATCH_END terminal_state=$state";break}
   after 20
  }
  flush stdout;end_insystem_source_probe;set found 1
 }
}
if {!$found} {error "V33 GAME/GARM/GDRV/BRD0 probes missing"}

