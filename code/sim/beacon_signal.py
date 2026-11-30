"""Decoded IR frequency transport; not a simulation of photodiode pulse edges."""
import json

CHANNEL = 12  # Webots transport ID, not the IR modulation frequency.
SWITCH_INTERVAL_MS = 30_000
PACKET_INTERVAL_MS = 50
SIGNAL_TIMEOUT_MS = 150
FREQUENCIES = (25, 662)


def frequency_at(time_ms):
    return FREQUENCIES[(time_ms // SWITCH_INTERVAL_MS) % len(FREQUENCIES)]


def packet_at(time_ms):
    return json.dumps({'beacon': 'sportsball', 'frequency_hz': frequency_at(time_ms),
                       'time_ms': time_ms}).encode('utf-8')


class BeaconReceiver:
    def __init__(self, device):
        self.device = device
        self.frequency = None
        self.last_emission_ms = None

    def read(self, now_ms):
        while self.device.getQueueLength():
            packet = self.device.getBytes()
            self.device.nextPacket()
            try:
                data = json.loads(packet)
            except (ValueError, UnicodeError):
                continue
            if not isinstance(data, dict) or data.get('beacon') != 'sportsball':
                continue
            frequency, emitted = data.get('frequency_hz'), data.get('time_ms')
            if (type(frequency) is not int or frequency not in FREQUENCIES or
                    type(emitted) is not int or not 0 <= now_ms-emitted <= SIGNAL_TIMEOUT_MS):
                continue
            if self.last_emission_ms is None or emitted >= self.last_emission_ms:
                self.frequency, self.last_emission_ms = frequency, emitted
        detected = (self.last_emission_ms is not None and
                    0 <= now_ms-self.last_emission_ms <= SIGNAL_TIMEOUT_MS)
        frequency = self.frequency if detected else None
        return {'raw_25hz': 25 if frequency == 25 else 0,
                'clamped_25hz': 25 if frequency == 25 else -1,
                'raw_662hz': 662 if frequency == 662 else 0,
                'clamped_662hz': 662 if frequency == 662 else -1}
