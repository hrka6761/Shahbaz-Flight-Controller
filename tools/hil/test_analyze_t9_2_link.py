import csv
import tempfile
import unittest
from pathlib import Path

from analyze_t9_2_link import EvidenceError, analyze


class T92AnalyzerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.tx = self.root / "tx.csv"
        self.rx = self.root / "rx.csv"
        self.commands = self.root / "commands.csv"
        self.rssi = self.root / "rssi.csv"
        self.status = self.root / "status.csv"
        self._write(self.tx, [
            "phone_id,probe_id,app_tx_us,fc_minus_app_offset_us,clock_uncertainty_us",
            "A,1,100000,1000,100",
            "A,2,200000,1000,100",
        ])
        self._write(self.rx, [
            "phone_id,probe_id,fc_rx_us",
            "A,1,111000",
            "A,2,211000",
        ])
        self._write(self.commands, [
            "phone_id,command_id,authenticated,session_valid,owner_phone_id,accepted,command_name,trigger",
            "A,1,true,true,A,true,MANUAL_CONTROL,USER",
            "B,2,true,true,A,false,MANUAL_CONTROL,USER",
            "B,3,false,false,A,false,MANUAL_CONTROL,UNAUTHENTICATED",
            "B,4,true,false,A,false,MANUAL_CONTROL,WRONG_SESSION",
        ])
        self._write(self.rssi, [
            "phone_id,sample_us,rssi_dbm,valid",
            "A,1000,-70,true",
            "A,2000,-80,true",
            "B,3000,-75,true",
            "A,4000,-90,false",
        ])
        self._write(self.status, [
            "sample_us,phone_id,connected,heartbeat_valid,green_led,red_led_mode,signal_quality,critical_warning_shown,sensor_id,sensor_valid,sensor_value_displayed_live",
            "1000,A,true,true,ON,OFF,CRITICAL,true,imu,true,true",
            "2000,A,false,false,OFF,BLINK_500MS,UNKNOWN,false,baro,false,false",
        ])

    def tearDown(self):
        self.temp.cleanup()

    @staticmethod
    def _write(path, lines):
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def _analyze(self, **overrides):
        options = {
            "distance_m": 50.0,
            "los_verified": True,
            "owner_phone": "A",
            "observer_phone": "B",
        }
        options.update(overrides)
        return analyze(self.tx, self.rx, self.commands, self.rssi, self.status, **options)

    def test_complete_evidence_passes_with_conservative_latency(self):
        report = self._analyze()
        self.assertEqual("PASS", report["overall"])
        self.assertEqual(2, report["probes"]["sent"])
        self.assertEqual(2, report["probes"]["within_limit"])
        self.assertAlmostEqual(10.1, report["probes"]["latency_upper_bound_ms"]["max"])
        self.assertEqual(0, report["commands"]["observer_accepted"])
        self.assertEqual(-75.0, report["rssi_dbm"]["median"])
        self.assertEqual(0, report["status"]["led_mismatches"])

    def test_missing_clock_calibration_blocks_latency_acceptance(self):
        self._write(self.tx, [
            "phone_id,probe_id,app_tx_us,fc_minus_app_offset_us,clock_uncertainty_us",
            "A,1,100000,,",
            "A,2,200000,1000,100",
        ])
        report = self._analyze()
        self.assertEqual("BLOCKED", report["checks"]["one_way_latency"]["status"])
        self.assertEqual("BLOCKED", report["overall"])
        self.assertEqual(1, report["probes"]["missing_clock_calibration"])

    def test_lost_packets_are_included_in_all_sent_denominator(self):
        self._write(self.rx, ["phone_id,probe_id,fc_rx_us", "A,1,111000"])
        report = self._analyze()
        self.assertEqual(1, report["probes"]["lost"])
        self.assertEqual(0.5, report["probes"]["within_limit_fraction_of_all_sent"])
        self.assertEqual("FAIL", report["checks"]["one_way_latency"]["status"])

    def test_observer_or_unauthorized_accepted_command_fails(self):
        self._write(self.commands, [
            "phone_id,command_id,authenticated,session_valid,owner_phone_id,accepted,command_name,trigger",
            "A,1,true,true,A,true,MANUAL_CONTROL,USER",
            "B,2,true,true,A,true,MANUAL_CONTROL,USER",
            "B,3,false,false,A,false,MANUAL_CONTROL,UNAUTHENTICATED",
            "B,4,true,false,A,false,MANUAL_CONTROL,WRONG_SESSION",
        ])
        report = self._analyze()
        self.assertEqual("FAIL", report["checks"]["two_phone_authorization"]["status"])
        self.assertEqual(1, report["commands"]["observer_accepted"])

    def test_critical_rssi_must_not_trigger_land(self):
        self._write(self.commands, [
            "phone_id,command_id,authenticated,session_valid,owner_phone_id,accepted,command_name,trigger",
            "A,1,true,true,A,true,MANUAL_CONTROL,USER",
            "B,2,true,true,A,false,MANUAL_CONTROL,USER",
            "B,3,false,false,A,false,MANUAL_CONTROL,UNAUTHENTICATED",
            "B,4,true,false,A,false,MANUAL_CONTROL,WRONG_SESSION",
            "A,5,true,true,A,true,LAND,RSSI_CRITICAL",
        ])
        report = self._analyze()
        self.assertEqual("FAIL", report["checks"]["critical_rssi_does_not_land"]["status"])

    def test_led_and_stale_sensor_mismatch_fail(self):
        self._write(self.status, [
            "sample_us,phone_id,connected,heartbeat_valid,green_led,red_led_mode,signal_quality,critical_warning_shown,sensor_id,sensor_valid,sensor_value_displayed_live",
            "1000,A,true,true,OFF,OFF,CRITICAL,false,imu,false,true",
        ])
        report = self._analyze()
        self.assertEqual("FAIL", report["checks"]["led_sync"]["status"])
        self.assertEqual("FAIL", report["checks"]["critical_signal_warning"]["status"])
        self.assertEqual("FAIL", report["checks"]["invalid_sensor_display"]["status"])

    def test_duplicate_transmit_probe_is_rejected(self):
        self._write(self.tx, [
            "phone_id,probe_id,app_tx_us,fc_minus_app_offset_us,clock_uncertainty_us",
            "A,1,100000,1000,100",
            "A,1,101000,1000,100",
        ])
        with self.assertRaises(EvidenceError):
            self._analyze()

    def test_distance_and_los_are_not_assumed(self):
        report = self._analyze(distance_m=49.0, los_verified=False)
        self.assertEqual("FAIL", report["checks"]["distance_and_los"]["status"])
        report = self._analyze(distance_m=50.0, los_verified=False)
        self.assertEqual("BLOCKED", report["checks"]["distance_and_los"]["status"])


if __name__ == "__main__":
    unittest.main()
