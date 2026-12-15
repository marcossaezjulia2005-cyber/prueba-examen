import json
import unittest
from unittest.mock import MagicMock
import tkinter as tk

import Spedrive


class TestVDA5050HMIApp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = tk.Tk()
        cls.root.withdraw()
        cls.app = Spedrive.VDA5050HMIApp(cls.root)

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()

    def setUp(self):
        self.app.header_id_counter = 1
        self.app.connected = True
        self.app.client = MagicMock()
        publish_result = MagicMock()
        publish_result.rc = 0
        self.app.client.publish.return_value = publish_result
        self.app._clear_trail()

    def test_build_vda5050_header_increments_id(self):
        h1 = self.app._build_vda5050_header()
        h2 = self.app._build_vda5050_header()
        self.assertEqual(h1["headerId"], 1)
        self.assertEqual(h2["headerId"], 2)
        self.assertEqual(h1["version"], "2.0.0")
        self.assertTrue(h1["timestamp"].endswith("Z"))

    def test_connection_state_updates(self):
        self.app._update_from_vda5050_connection({"connectionState": "ONLINE"})
        self.assertEqual(self.app.var_agv_conn.get(), "AGV: ONLINE")

        self.app._update_from_vda5050_connection({"connectionState": "CONNECTIONBROKEN"})
        self.assertEqual(self.app.var_agv_conn.get(), "AGV: CONNECTIONBROKEN")

    def test_state_telemetry_and_errors(self):
        sample_state = {
            "batteryState": {"batteryCharge": 82.5, "batteryVoltage": 48.2, "charging": True, "batteryHealth": 95},
            "operatingMode": "AUTOMATIC",
            "driving": True,
            "paused": False,
            "safetyState": {"eStop": "NONE"},
            "errors": [{"errorType": "obstacleError", "errorLevel": "WARNING", "errorDescription": "Path blocked"}],
            "orderId": "ORD-100",
            "orderUpdateId": 2,
            "lastNodeId": "N4",
            "actionStates": [{"actionId": "a1", "actionType": "pick", "actionStatus": "RUNNING", "resultDescription": ""}],
            "forkState": {"forkHeight": 0.45},
            "agvPosition": {"x": 12.5, "y": -3.25, "theta": 1.5708, "mapId": "plant_1"},
        }
        self.app._update_from_vda5050_state(sample_state)

        self.assertEqual(self.app.var_bat_pct.get(), "82.5 %")
        self.assertEqual(self.app.var_op_mode.get(), "AUTOMATIC")
        self.assertEqual(self.app.var_errors_summary.get(), "1 (WARNING)")
        self.assertEqual(self.app.var_order_id.get(), "ORD-100")
        self.assertEqual(self.app.var_fork_height.get(), "0.45 m")
        self.assertEqual(self.app.var_map_id.get(), "plant_1")
        self.assertEqual(len(self.app.trail_points), 1)

    def test_send_platform_action_publishes_instant_action(self):
        self.app.var_action_mode.set("pick/drop")
        self.app.send_platform_action("UP")

        self.app.client.publish.assert_called_once()
        topic, raw_payload = self.app.client.publish.call_args[0][:2]
        self.assertTrue(topic.endswith("/instantActions"))
        payload = json.loads(raw_payload)
        self.assertEqual(payload["actions"][0]["actionType"], "pick")
        self.assertEqual(payload["actions"][0]["actionParameters"], [])

    def test_radar_zoom_clamping_and_clear(self):
        self.app.trail_points = [(1.0, 2.0), (3.0, 4.0)]
        self.app._zoom_radar(100.0)
        self.assertEqual(self.app.radar_scale, 80.0)
        self.app._zoom_radar(0.001)
        self.assertEqual(self.app.radar_scale, 2.0)
        self.app._clear_trail()
        self.assertEqual(self.app.trail_points, [])

    def test_default_base_topic_and_visualization(self):
        self.assertEqual(self.app._get_base_topic(), "VDA/V2.0.0/T300/001/robot")
        self.app._update_from_vda5050_visualization({
            "agvPosition": {"x": 0.0425, "y": -0.0251, "theta": 0.026, "mapId": "0#0#MapaEquipo04"}
        })
        self.assertEqual(self.app.var_map_id.get(), "0#0#MapaEquipo04")
        self.assertEqual(self.app.var_pos_x.get(), "0.043 m")

        self.app._update_from_vda5050_factsheet({
            "typeSpecification": {"agvClass": "FORKLIFT", "maxLoadMass": 300},
            "physicalParameters": {"speedMax": 1.2, "heightMax": 1.35},
        })


if __name__ == "__main__":
    unittest.main()
