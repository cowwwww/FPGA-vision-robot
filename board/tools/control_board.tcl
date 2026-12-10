# V34 bounded USB-Blaster controls. Run through robot_control.py or quartus_stp -t.
# Loading with ::robot_control_library_only=1 exposes the pure parser and protocol
# functions to host-only transport tests without loading any Quartus packages.
namespace eval ::robot_control {}

proc ::robot_control::usage {} {
    return {Usage: quartus_stp -t board/tools/control_board.tcl [options] command
  status                          Read CTRL and available diagnostic probes
  key N [milliseconds]            Press KEY0..KEY3, default 200 ms
  start [milliseconds]            KEY2; starts the ordinary mission
  stop                            Stop immediately and keep manual hold
  reverse [milliseconds] [speed]  Operator diagnostic only; default 200 ms, speed 80
Options: --hardware EXACT_NAME --device EXACT_NAME --help
Duration: 10..1000 ms, in multiples of 10. Normalized speed: 1..120.
Reverse is never part of the autonomous mission; it brakes for 100 ms first.
Reverse stops automatically. Start continues the mission after KEY2 releases.
Physical SW9 and stop conditions still apply. Requires the V34 CTRL firmware.}
}

proc ::robot_control::number {text label minimum maximum} {
    if {![regexp {^[0-9]+$} $text]} {error "$label must be a decimal integer"}
    # scan avoids Tcl treating leading zeroes as octal.
    scan $text %d value
    if {$value < $minimum || $value > $maximum} {
        error "$label must be $minimum..$maximum"
    }
    return $value
}

proc ::robot_control::parse_arguments {arguments} {
    set options [dict create hardware "" device "" command "" opcode 0 keymask 0 duration_ms 0 speed 0 help 0]
    set words {}
    for {set n 0} {$n < [llength $arguments]} {incr n} {
        set arg [lindex $arguments $n]
        switch -- $arg {
            --help - -h {dict set options help 1}
            --hardware - --device {
                incr n
                if {$n >= [llength $arguments] || [lindex $arguments $n] eq ""} {error "$arg requires a name"}
                dict set options [string range $arg 2 end] [lindex $arguments $n]
            }
            default {
                if {[string match --* $arg]} {error "Unknown option: $arg"}
                lappend words $arg
            }
        }
    }
    if {[dict get $options help]} {return $options}
    if {![llength $words]} {error "A command is required; use --help"}
    set command [lindex $words 0]
    set values [lrange $words 1 end]
    dict set options command $command
    switch -- $command {
        status - stop {
            if {[llength $values]} {error "$command does not accept positional arguments"}
        }
        key - start {
            if {$command eq "start"} {set values [linsert $values 0 2]}
            if {[llength $values] < 1 || [llength $values] > 2} {error "Use key N ?milliseconds?"}
            set key [number [lindex $values 0] KEY 0 3]
            set duration 200
            if {[llength $values] == 2} {set duration [number [lindex $values 1] milliseconds 10 1000]}
            dict set options opcode 1
            dict set options keymask [expr {1 << $key}]
            dict set options duration_ms $duration
        }
        reverse {
            if {[llength $values] > 2} {error "Use reverse ?milliseconds? ?speed?"}
            set duration 200; set speed 80
            if {[llength $values] >= 1} {set duration [number [lindex $values 0] milliseconds 10 1000]}
            if {[llength $values] == 2} {set speed [number [lindex $values 1] speed 1 120]}
            dict set options opcode 2
            dict set options duration_ms $duration
            dict set options speed $speed
        }
        default {error "Unknown command: $command"}
    }
    if {[dict get $options duration_ms] % 10 != 0} {error "milliseconds must be a multiple of 10"}
    return $options
}

proc ::robot_control::from_bits {bits} {
    if {![regexp {^[01]+$} $bits]} {error "Probe returned an invalid binary word"}
    set value 0
    foreach bit [split $bits ""] {set value [expr {($value << 1) | $bit}]}
    return $value
}

proc ::robot_control::to_bits {value width} {
    set bits ""
    for {set n [expr {$width-1}]} {$n >= 0} {incr n -1} {append bits [expr {($value >> $n) & 1}]}
    return $bits
}

proc ::robot_control::hex_word {value digits} {
    set result "0x"
    for {set n [expr {$digits-1}]} {$n >= 0} {incr n -1} {
        append result [string index 0123456789ABCDEF [expr {($value >> (4*$n)) & 15}]]
    }
    return $result
}

proc ::robot_control::stable_read {index {width 0}} {
    for {set n 0} {$n < 20} {incr n} {
        set first [read_probe_data -instance_index $index]
        after 2
        set second [read_probe_data -instance_index $index]
        if {$first eq $second} {
            if {$width && [string length $second] != $width} {error "CTRL width mismatch; V34 requires $width probe bits"}
            return [from_bits $second]
        }
    }
    error "Probe did not produce a stable pair of readings"
}

proc ::robot_control::signed16 {value} {
    set value [expr {$value & 65535}]
    return [expr {$value >= 32768 ? $value - 65536 : $value}]
}

proc ::robot_control::decode_ctrl {value} {
    set fields [dict create accepted_source [hex_word [expr {$value >> 96}] 8] \
        sent_left_mmps [signed16 [expr {$value >> 80}]] \
        sent_right_mmps [signed16 [expr {$value >> 64}]]]
    foreach {name shift mask} {
        version 24 255 ack_seq 16 255 error 12 15 virtual_keys 8 15
        manual_hold 7 1 reverse_active 6 1 physical_blocked 5 1
        transport_inhibit 4 1 stopped 3 1 cfg_done 2 1 hard_inhibited 1 1 busy 0 1
    } {dict set fields $name [expr {($value >> $shift) & $mask}]}
    return $fields
}

proc ::robot_control::read_ctrl {index} {
    set value [stable_read $index 128]
    set fields [decode_ctrl $value]
    if {[dict get $fields version] != 34} {
        error "Unsupported CTRL firmware [dict get $fields version]; program V34 before sending controls"
    }
    return [list $value $fields]
}

proc ::robot_control::select_target {options} {
    set matches {}
    set discovery_errors {}
    foreach hardware [get_hardware_names] {
        if {[dict get $options hardware] ne "" && $hardware ne [dict get $options hardware]} {continue}
        if {[catch {get_device_names -hardware_name $hardware} devices]} {
            lappend discovery_errors "$hardware: $devices"; continue
        }
        foreach device $devices {
            if {![string match *5CSE* $device] && ![string match *02D120DD* $device]} {continue}
            if {[dict get $options device] ne "" && $device ne [dict get $options device]} {continue}
            if {[catch {get_insystem_source_probe_instance_info -hardware_name $hardware -device_name $device} instances]} {
                lappend discovery_errors "$hardware / $device: $instances"; continue
            }
            set probes [dict create]
            foreach instance $instances {
                set id [lindex $instance 3]
                if {[dict exists $probes $id] && $id eq "CTRL"} {error "Multiple CTRL instances on $hardware / $device"}
                dict set probes $id [lindex $instance 0]
            }
            if {[dict exists $probes CTRL]} {lappend matches [dict create hardware $hardware device $device probes $probes]}
        }
    }
    if {![llength $matches]} {
        set detail ""
        if {[llength $discovery_errors]} {set detail " ([join $discovery_errors {; }])"}
        error "No matching DE1-SoC with CTRL found; connect USB-Blaster and program V34$detail"
    }
    if {[llength $matches] != 1} {
        set names {}
        foreach target $matches {lappend names "[dict get $target hardware] / [dict get $target device]"}
        error "Target is ambiguous: [join $names {; }]. Use --hardware and --device with exact names"
    }
    return [lindex $matches 0]
}

proc ::robot_control::check_rejection {fields} {
    set code [dict get $fields error]
    if {$code == 1} {error "FPGA rejected an invalid control command (error 1)"}
    if {$code == 2} {error "Control blocked or aborted by a physical/camera safety condition (error 2); read status"}
    if {$code != 0} {error "FPGA reported control error $code"}
}

proc ::robot_control::send_command {index options} {
    lassign [read_ctrl $index] value fields
    set old_seq [dict get $fields ack_seq]
    set payload [expr {([dict get $options opcode] << 20) | ([dict get $options keymask] << 16) | \
        (([dict get $options duration_ms]/10) << 8) | [dict get $options speed]}]
    # Payload settles before the independently synchronized sequence changes.
    write_source_data -instance_index $index -value [to_bits [expr {($old_seq << 24) | $payload}] 32]
    after 10
    lassign [read_ctrl $index] value fields
    if {[dict get $fields ack_seq] != $old_seq} {error "Another controller changed the sequence while staging; command was not committed"}
    set sequence [expr {($old_seq + 1) & 255}]
    set command_word [expr {($sequence << 24) | $payload}]
    write_source_data -instance_index $index -value [to_bits $command_word 32]
    set deadline [expr {[clock milliseconds] + 1500}]
    while {1} {
        lassign [read_ctrl $index] value fields
        if {[dict get $fields ack_seq] == $sequence} {
            if {($value >> 96) != $command_word} {error "Acknowledgement source mismatch; another controller may be active"}
            check_rejection $fields
            break
        }
        if {[dict get $fields ack_seq] != $old_seq} {error "Command superseded before acknowledgement by another controller"}
        if {[clock milliseconds] >= $deadline} {error "Timed out waiting for FPGA acknowledgement; command outcome is unknown, read status"}
        after 5
    }
    # Hardware owns pulse duration and auto-stop. This wait verifies completion;
    # killing this process does not lengthen the FPGA's bounded action.
    set deadline [expr {[clock milliseconds] + [dict get $options duration_ms] + 1600}]
    while {[dict get $fields busy]} {
        if {[clock milliseconds] >= $deadline} {error "Timed out waiting for bounded command completion; read status"}
        after 5
        lassign [read_ctrl $index] value fields
        if {[dict get $fields ack_seq] != $sequence} {error "Command superseded by another controller while waiting"}
        check_rejection $fields
    }
    return [list $value $fields]
}

proc ::robot_control::execute {options} {
    set target [select_target $options]
    set probes [dict get $target probes]
    set ctrl_index [dict get $probes CTRL]
    start_insystem_source_probe -hardware_name [dict get $target hardware] -device_name [dict get $target device]
    # Tcl 8.5-compatible finally: always end an opened session, including errors.
    set failed [catch {
        if {[dict get $options command] eq "status"} {
            lassign [read_ctrl $ctrl_index] value fields
        } else {
            lassign [send_command $ctrl_index $options] value fields
        }
        set raw [dict create CTRL [hex_word $value 32]]
        set probe_errors [dict create]
        foreach id {BRD0 HEXS GAME JUNC GARM GDRV} {
            if {![dict exists $probes $id]} {continue}
            if {[catch {stable_read [dict get $probes $id]} diagnostic]} {
                dict set probe_errors $id $diagnostic
            } else {
                set width 8
                if {$id eq "HEXS"} {set width 11}
                if {$id eq "GARM"} {set width 32}
                # Diagnostics can grow between releases; never truncate them.
                while {$diagnostic >> (4*$width)} {incr width}
                dict set raw $id [hex_word $diagnostic $width]
            }
        }
        set result [dict create ok 1 command [dict get $options command] \
            hardware [dict get $target hardware] device [dict get $target device] \
            ctrl $fields probes $raw probe_errors $probe_errors]
    } detail error_options]
    set close_failed [catch {end_insystem_source_probe} close_detail]
    if {$failed} {return -options $error_options $detail}
    if {$close_failed} {error "Could not close probe session: $close_detail"}
    return $result
}

proc ::robot_control::json_string {value} {
    set result "\""
    foreach char [split $value ""] {
        scan $char %c code
        switch -- $char {
            "\"" {append result {\"}}
            "\\" {append result {\\}}
            default {
                if {$code < 32} {append result [format {\u%04x} $code]} else {append result $char}
            }
        }
    }
    append result "\""
    return $result
}

proc ::robot_control::json_dict {value {numbers 0}} {
    set parts {}
    dict for {key item} $value {
        if {$numbers && $key ne "accepted_source"} {set encoded $item} else {set encoded [json_string $item]}
        lappend parts "[json_string $key]:$encoded"
    }
    return "\{[join $parts ,]\}"
}

proc ::robot_control::result_json {result} {
    set parts [list "\"ok\":[expr {[dict get $result ok] ? {true} : {false}}]"]
    dict for {key item} $result {
        if {$key eq "ok"} {continue}
        switch -- $key {
            ctrl {set encoded [json_dict $item 1]}
            probes - probe_errors {set encoded [json_dict $item]}
            default {set encoded [json_string $item]}
        }
        lappend parts "[json_string $key]:$encoded"
    }
    return "\{[join $parts ,]\}"
}

proc ::robot_control::main {arguments} {
    set failed [catch {
        set options [parse_arguments $arguments]
        if {[dict get $options help]} {puts [usage]; return 0}
        load_package insystem_source_probe
        load_package jtag
        set result [execute $options]
    } detail]
    # A return inside catch has code 2, used only for --help above.
    if {$failed == 2} {return $detail}
    if {$failed} {
        puts stderr "ERROR: $detail"
        puts "ROBOT_CONTROL_RESULT [result_json [dict create ok 0 error $detail]]"
        return 1
    }
    puts "ROBOT_CONTROL_RESULT [result_json $result]"
    return 0
}

if {![info exists ::robot_control_library_only]} {exit [::robot_control::main $argv]}
