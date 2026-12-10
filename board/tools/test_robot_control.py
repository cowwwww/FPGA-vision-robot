"""Host-only behavioral tests; never open a cable or write FPGA sources."""
import importlib.util
import contextlib
import io
import json
from pathlib import Path
import unittest

HERE = Path(__file__).resolve().parent


class HostArguments(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module_path = HERE / "robot_control.py"
        if cls.module_path.exists():
            spec = importlib.util.spec_from_file_location("robot_control", cls.module_path)
            cls.control = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(cls.control)

    def setUp(self):
        self.assertTrue(self.module_path.exists(), "robot_control.py has not been implemented")

    def test_reverse_defaults_and_explicit_device_are_preserved(self):
        args = self.control.parse_arguments(["reverse", "--hardware", "USB-Blaster [1]", "--device", "@1: 5CSEMA5"])
        self.assertEqual(self.control.tcl_arguments(args), ["--hardware", "USB-Blaster [1]", "--device", "@1: 5CSEMA5", "reverse", "200", "80"])

    def test_all_keys_and_start_alias(self):
        for key in range(4):
            self.assertEqual(self.control.tcl_arguments(self.control.parse_arguments(["key", str(key), "300"])), ["key", str(key), "300"])
        self.assertEqual(self.control.tcl_arguments(self.control.parse_arguments(["start"])), ["key", "2", "200"])

    def test_invalid_commands_fail_before_transport_selection(self):
        for argv in (["key", "4"], ["key", "-1"], ["reverse", "0"], ["reverse", "1001"], ["reverse", "205"], ["reverse", "200", "121"], ["reverse", "200", "0"], ["status", "extra"], ["stop", "200"]):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.control.parse_arguments(argv)

    def test_machine_result_isolated_from_quartus_log(self):
        expected = {"ok": True, "command": "status", "ctrl": {"version": 34}}
        output = "Quartus Prime Signal Tap\nROBOT_CONTROL_RESULT " + json.dumps(expected) + "\nInfo: finished\n"
        self.assertEqual(self.control.parse_result(output), expected)
        with self.assertRaises(ValueError):
            self.control.parse_result("Info: succeeded but no control result")


class TclTransport(unittest.TestCase):
    def setUp(self):
        self.script = HERE / "control_board.tcl"
        self.assertTrue(self.script.exists(), "control_board.tcl has not been implemented")
        import tkinter
        self.tcl = tkinter.Tcl()
        self.tcl.eval("set ::robot_control_library_only 1")
        self.tcl.call("source", str(self.script))
        self.tcl.eval(r'''
            set ::opens 0; set ::closes 0; set ::writes {}; set ::ticks 0
            set ::ack 7; set ::accepted 0; set ::version 34; set ::error 0
            set ::complete_at 0; set ::ack_enabled 1; set ::devices {5CSEMA5}
            set ::control_present 1; set ::rejection 0
            proc get_hardware_names {} { return {USB-Blaster} }
            proc get_device_names {args} { return $::devices }
            proc get_insystem_source_probe_instance_info {args} {
                if {!$::control_present} {return {{1 0 32 BRD0}}}
                return {{0 32 128 CTRL} {1 0 32 BRD0} {2 0 42 HEXS}}
            }
            proc start_insystem_source_probe {args} {incr ::opens}
            proc end_insystem_source_probe {} {incr ::closes}
            rename after real_after
            proc after {milliseconds} {incr ::ticks $milliseconds}
            proc clock {operation} {
                if {$operation ne "milliseconds"} {error "Unexpected clock operation"}
                return $::ticks
            }
            proc bits {value width} {
                set out ""
                for {set n [expr {$width-1}]} {$n>=0} {incr n -1} {
                    append out [expr {($value >> $n) & 1}]
                }
                return $out
            }
            proc read_probe_data {args} {
                set idx [lindex $args 1]
                if {$idx != 0} {return [bits 0 42]}
                set busy [expr {$::ticks < $::complete_at}]
                set low [expr {($::version << 24) | ($::ack << 16) | ($::error << 12) | 4 | $busy}]
                return [bits [expr {($::accepted << 96) | $low}] 128]
            }
            proc write_source_data {args} {
                set where [lsearch -exact $args -value]
                set value [lindex $args [expr {$where+1}]]
                # Production sends an explicit binary word, not decimal strings.
                if {![regexp {^[01]{32}$} $value]} {error "source word must be 32 binary bits"}
                set word 0
                foreach bit [split $value ""] {set word [expr {($word << 1) | $bit}]}
                lappend ::writes [list $::ticks $word]
                set seq [expr {($word >> 24) & 255}]
                if {$seq != $::ack && $::ack_enabled} {
                    set ::ack $seq; set ::accepted $word; set ::error $::rejection
                    set ::complete_at [expr {$::ticks + 100 + (($word >> 8) & 255)*10}]
                }
            }
        ''')

    def execute(self, *args):
        return self.tcl.call("::robot_control::execute", self.tcl.call("::robot_control::parse_arguments", args))

    def test_staging_ack_and_bounded_completion(self):
        result = self.execute("reverse", "200", "80")
        writes = self.tcl.splitlist(self.tcl.getvar("writes"))
        self.assertEqual(len(writes), 2)
        stage = self.tcl.splitlist(writes[0]); commit = self.tcl.splitlist(writes[1])
        self.assertEqual(int(stage[1]), (7 << 24) | (2 << 20) | (20 << 8) | 80)
        self.assertEqual(int(commit[1]), (8 << 24) | (2 << 20) | (20 << 8) | 80)
        self.assertGreaterEqual(int(commit[0]) - int(stage[0]), 10)
        self.assertGreaterEqual(int(self.tcl.getvar("ticks")), int(commit[0]) + 300)
        self.assertEqual(int(self.tcl.getvar("opens")), 1)
        self.assertEqual(int(self.tcl.getvar("closes")), 1)
        self.assertEqual(int(self.tcl.call("dict", "get", result, "ctrl", "ack_seq")), 8)

    def test_status_never_writes(self):
        self.execute("status")
        self.assertEqual(self.tcl.getvar("writes"), "")
        self.assertEqual(self.tcl.getvar("closes"), 1)

    def test_ambiguous_target_does_not_open_or_write(self):
        self.tcl.eval("set ::devices {5CSEMA5-A 5CSEMA5-B}")
        with self.assertRaisesRegex(Exception, "ambiguous"):
            self.execute("key", "1")
        self.assertEqual(int(self.tcl.getvar("opens")), 0)
        self.assertEqual(self.tcl.getvar("writes"), "")
        self.execute("--device", "5CSEMA5-B", "stop")
        self.assertEqual(self.tcl.getvar("opens"), 1)

    def test_missing_ctrl_or_stale_firmware_cannot_write(self):
        self.tcl.eval("set ::control_present 0")
        with self.assertRaisesRegex(Exception, "CTRL"):
            self.execute("key", "2")
        self.tcl.eval("set ::control_present 1; set ::version 33")
        with self.assertRaisesRegex(Exception, "firmware"):
            self.execute("key", "2")
        self.assertEqual(self.tcl.getvar("writes"), "")
        self.assertEqual(self.tcl.getvar("closes"), 1)

    def test_rejection_and_missing_ack_close_session(self):
        self.tcl.eval("set ::rejection 2")
        with self.assertRaisesRegex(Exception, "aborted"):
            self.execute("reverse")
        self.assertEqual(self.tcl.getvar("closes"), 1)
        self.tcl.eval("set ::rejection 0; set ::complete_at 0; set ::ack_enabled 0")
        with self.assertRaisesRegex(Exception, "acknowledgement"):
            self.execute("key", "3")
        self.assertEqual(self.tcl.getvar("closes"), 2)

    def test_sequence_wrap_and_all_key_masks(self):
        for key in range(4):
            self.tcl.eval("set ::ack 255; set ::complete_at 0; set ::writes {}")
            self.execute("key", str(key))
            writes = self.tcl.splitlist(self.tcl.getvar("writes"))
            word = int(self.tcl.splitlist(writes[1])[1])
            self.assertEqual(word, (1 << 20) | (1 << (16+key)) | (20 << 8))

    def test_json_preserves_big_probe_and_signed_speed(self):
        result = self.execute("status")
        decoded = json.loads(self.tcl.call("::robot_control::result_json", result))
        self.assertTrue(decoded["ok"])
        self.assertEqual(decoded["ctrl"]["version"], 34)
        word = (0xFEDCBA98 << 96) | (0xFFB0 << 80) | (0xFFA6 << 64) | (34 << 24)
        fields = self.tcl.call("::robot_control::decode_ctrl", str(word))
        self.assertEqual(int(self.tcl.call("dict", "get", fields, "sent_left_mmps")), -80)
        self.assertEqual(int(self.tcl.call("dict", "get", fields, "sent_right_mmps")), -90)
        self.assertEqual(self.tcl.call("dict", "get", fields, "accepted_source"), "0xFEDCBA98")
        self.assertEqual(self.tcl.call("::robot_control::hex_word", str(word), 32), f"0x{word:032X}")
        text = 'USB "cable" \\ name\nnew line'
        self.assertEqual(json.loads(self.tcl.call("::robot_control::json_string", text)), text)

    def test_tcl_rejects_invalid_input_before_discovery(self):
        self.tcl.eval('rename get_hardware_names real_get_hardware_names; proc get_hardware_names {} {error "HARDWARE WAS ACCESSED"}')
        for args in (("key", "4"), ("reverse", "201"), ("reverse", "200", "121"), ("status", "extra")):
            with self.subTest(args=args), self.assertRaises(Exception) as error:
                self.execute(*args)
            self.assertNotIn("HARDWARE WAS ACCESSED", str(error.exception))

    def test_ack_source_mismatch_closes_session(self):
        self.tcl.eval('rename write_source_data real_write; proc write_source_data {args} {real_write {*}$args; set ::accepted 1}')
        with self.assertRaisesRegex(Exception, "source mismatch"):
            self.execute("reverse")
        self.assertEqual(int(self.tcl.getvar("closes")), 1)


if __name__ == "__main__":
    unittest.main()
