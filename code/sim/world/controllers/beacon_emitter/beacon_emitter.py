"""Broadcast the beacon's alternating modulation frequency over Webots IR."""
import math
from pathlib import Path
import sys
from controller import Robot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from beacon_signal import PACKET_INTERVAL_MS, frequency_at, packet_at


def main():
    robot = Robot()
    step = int(robot.getBasicTimeStep())
    period = math.ceil(PACKET_INTERVAL_MS/step)*step
    emitter = robot.getDevice('beacon_ir_emitter')
    previous = None
    while robot.step(period) != -1:
        now_ms = round(robot.getTime()*1000)
        frequency = frequency_at(now_ms)
        emitter.send(packet_at(now_ms))
        if frequency != previous:
            print(f'IR beacon: {frequency} Hz at {now_ms/1000:g} simulation seconds', flush=True)
            previous = frequency


if __name__ == '__main__':
    main()
