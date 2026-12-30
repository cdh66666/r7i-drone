import unittest
from unittest.mock import patch
from air_link import AirLink, match_adapter


class RouteTests(unittest.TestCase):
    def test_correct_adapter_only(self):
        a = "    Name : WLAN 2\r\n    State : connected\r\n    SSID : R7i-Drone\r\n    AP BSSID : 02:00:00:00:09:01\r\n"
        b = "    Name : WLAN\r\n    SSID : SCF-Corp\r\n    AP BSSID : ff:ff:ff:ff:ff:ff\r\n"
        self.assertTrue(match_adapter(b + "\r\n" + a, "WLAN 2", "R7i-Drone", "02:00:00:00:09:01"))
        self.assertFalse(match_adapter(b + "\r\n" + a, "WLAN", "R7i-Drone", "02:00:00:00:09:01"))
        self.assertFalse(match_adapter(a, "WLAN 2", "R7i-Drone", "02:00:00:00:09:02"))

    def test_unrelated_network(self):
        radio = AirLink("192.168.4.1")
        with patch.object(radio, "route", return_value="192.168.10.45"):
            self.assertIsNone(radio.check())
