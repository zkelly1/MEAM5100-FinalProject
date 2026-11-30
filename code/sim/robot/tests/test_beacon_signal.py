"""Check alternation boundaries and loss of the spatial IR signal."""
from collections import deque
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from beacon_signal import BeaconReceiver, frequency_at, packet_at


class Receiver:
    def __init__(self, *packets):
        self.packets = deque(packets)

    def getQueueLength(self):
        return len(self.packets)

    def getBytes(self):
        return self.packets[0]

    def nextPacket(self):
        self.packets.popleft()


class BeaconTests(unittest.TestCase):
    def test_schedule_boundaries_and_repeat(self):
        for time_ms, expected in [(0, 25), (29_999, 25), (30_000, 662),
                                  (59_999, 662), (60_000, 25), (90_000, 662)]:
            with self.subTest(time_ms=time_ms):
                self.assertEqual(frequency_at(time_ms), expected)
                self.assertEqual(json.loads(packet_at(time_ms))['frequency_hz'], expected)

    def test_no_detection_without_a_received_packet(self):
        reader = BeaconReceiver(Receiver())
        for now in (0, 30_000, 60_000):
            self.assertEqual(reader.read(now), {'raw_25hz': 0, 'clamped_25hz': -1,
                                               'raw_662hz': 0, 'clamped_662hz': -1})

    def test_switch_clears_the_previous_frequency(self):
        device = Receiver(packet_at(29_950))
        reader = BeaconReceiver(device)
        self.assertEqual(reader.read(29_952)['clamped_25hz'], 25)
        device.packets.append(packet_at(30_000))
        reading = reader.read(30_002)
        self.assertEqual(reading['raw_25hz'], 0)
        self.assertEqual(reading['clamped_25hz'], -1)
        self.assertEqual(reading['raw_662hz'], 662)
        self.assertEqual(reading['clamped_662hz'], 662)

    def test_loss_of_sight_expires_and_reacquires(self):
        device = Receiver(packet_at(100))
        reader = BeaconReceiver(device)
        self.assertEqual(reader.read(102)['clamped_25hz'], 25)
        self.assertEqual(reader.read(250)['clamped_25hz'], 25)
        self.assertEqual(reader.read(252)['clamped_25hz'], -1)
        device.packets.append(packet_at(30_050))
        self.assertEqual(reader.read(30_052)['clamped_662hz'], 662)

    def test_bad_stale_and_future_packets_do_not_create_detections(self):
        reader = BeaconReceiver(Receiver(b'bad json', b'[]', packet_at(0), packet_at(1000),
            b'{"beacon":"sportsball","frequency_hz":100,"time_ms":500}'))
        self.assertEqual(reader.read(500)['clamped_25hz'], -1)
        self.assertEqual(reader.read(500)['clamped_662hz'], -1)

    def test_backlog_uses_newest_emission(self):
        reader = BeaconReceiver(Receiver(packet_at(30_000), packet_at(29_950)))
        self.assertEqual(reader.read(30_002)['clamped_662hz'], 662)


if __name__ == '__main__':
    unittest.main()
