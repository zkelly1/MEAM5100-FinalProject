"""Run the real robot loop and HTTP handlers against Webots hardware adapters."""
import json
import math
import os
from pathlib import Path
import sys
from controller import Supervisor as Robot

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]/'firmware'))
sys.path.insert(0, str(HERE.parents[2]))
from beacon_signal import BeaconReceiver
from dashboard_bridge import Exchange, start_server
from native import Firmware
from simulation_feedback import snapshot
from path_overlay import PathOverlay


def motor_torque(duty, velocity, stall_torque, free_speed, brake=False):
    # Provisional DC motor plant; firmware motor.cpp owns the PI/PWM commands.
    if duty == 0 and not brake:
        return 0.0  # Coast when both H-bridge inputs are low.
    torque = stall_torque*(duty-velocity/free_speed)
    return max(-stall_torque, min(stall_torque, torque))


def distance_sample(value, maximum_mm):
    if not math.isfinite(value) or value < 0:
        return None  # Missing or failed sensor sample.
    if value >= maximum_mm:
        return {"status": "NoWallDetected"}
    return round(value)


def vive_heading(front, back):
    # Match the hardware driver's atan2 in raw Vive coordinates. Physical yaw
    # differs because the field's X and Y axes have different coordinate scales.
    dx, dy = front[0] - back[0], front[1] - back[1]
    return math.degrees(math.atan2(dy, dx)) if dx or dy else None


def main():
    robot = Robot()
    path_overlay = PathOverlay(robot)
    step = int(robot.getBasicTimeStep())
    config = json.loads((HERE.parents[1] / 'config/robot.json').read_text())
    period = math.ceil(config['firmware']['distance_period_ms'] / step)*step
    firmware = Firmware()
    motors = [robot.getDevice(f'{side}_motor') for side in ('left', 'right')]
    servos = {name: robot.getDevice(name+'_servo') for name in config['servos']}
    servo_positions = {name: robot.getDevice(name+'_position') for name in servos}
    for name, device in servo_positions.items():
        device.enable(step)
        cfg = config['servos'][name]
        servos[name].setPosition(math.radians((90-cfg['zero_degrees'])*cfg['scale']))
    encoders = [robot.getDevice(f'{side}_encoder') for side in ('left', 'right')]
    sensors = {side: robot.getDevice(side.replace('_', ' '))
               for side in config['firmware']['distance_channels']}
    gps, attitude = robot.getDevice('ground_truth_position'), robot.getDevice('ground_truth_attitude')
    ir_receiver = robot.getDevice('beacon_ir_receiver')
    ir_receiver.enable(step)
    beacon = BeaconReceiver(ir_receiver)
    for motor in motors:
        motor.setTorque(0)
    for device in [*encoders, gps, attitude]:
        device.enable(step)
    for device in sensors.values():
        device.enable(period)
    exchange = Exchange()
    server = start_server(exchange, HERE.parents[3]/'src/desktop_controller',
                          int(os.environ.get('TEAM12_SIM_PORT', '8080')))
    print(f'Firmware simulator dashboard: http://127.0.0.1:{server.server_port}/?sim=1', flush=True)
    print('Running robot.ino + original states, HTTP handlers, motor PI and arm driver. Use real-time speed.', flush=True)
    previous_angles = [None, None]
    travel = [0.0, 0.0]
    calibration = [config['firmware']['encoder_edges_per_turn']]*2
    free_speed = config['assumed']['motor_free_speed_rpm']*math.pi/30
    inputs = {'time_ms': 0, 'distance': {side: None for side in sensors},
              'vive': {'front': None, 'back': None, 'heading': None},
              'encoder_counts': [0, 0], **config['simulation_inputs']}
    try:
        while robot.step(step) != -1:
            now = robot.getTime()
            angles = [e.getValue() for e in encoders]
            feedback = snapshot({name: sensor.getValue() for name, sensor in servo_positions.items()},
                                angles, previous_angles, step/1000, config['servos'], round(now*1000))
            deltas = [a-b if b is not None and math.isfinite(a) and math.isfinite(b) else 0 for a, b in zip(angles, previous_angles)]
            previous_angles = angles
            travel = [total+abs(delta) for total, delta in zip(travel, deltas)]
            inputs['encoder_counts'] = [int(t/(2*math.pi)*edges) for t, edges in zip(travel, calibration)]
            inputs['time_ms'] = round(now*1000)
            # An explicit config key (including null) remains a test override.
            if 'beacon' not in config['simulation_inputs']:
                inputs['beacon'] = beacon.read(inputs['time_ms'])
            if now >= period/1000:
                for side, sensor in sensors.items():
                    value = sensor.getValue()
                    inputs['distance'][side] = distance_sample(value, config['assumed']['sensor_max_range']*1000)
            position, yaw = gps.getValues(), attitude.getRollPitchYaw()[2]
            def vive_point(offset):
                x, y = position[0]+offset*math.cos(yaw), position[1]+offset*math.sin(yaw)
                return [round(1000+(x/0.0254+72)*7000/144), round(1000+(y/0.0254+30)*7000/60)]
            if all(math.isfinite(v) for v in (*position, yaw)):
                front, back = vive_point(.04), vive_point(-.04)
                inputs['vive'] = {'front': front, 'back': back, 'heading': vive_heading(front, back)}
            else:
                inputs['vive'] = {'front': None, 'back': None, 'heading': None}
            request = exchange.take()
            result = firmware.step(inputs, request['method'] if request else '', request['body'] if request else '')
            path_overlay.update(result.get('navigation', {}).get('points', []))
            for name, degrees in result.get('servo_degrees', {}).items():
                cfg = config['servos'][name]
                target = math.radians((degrees-cfg['zero_degrees'])*cfg['scale'])
                servos[name].setPosition(max(cfg['min_position'], min(cfg['max_position'], target)))
            # Keep actual simulated joint feedback separate from firmware's last-command telemetry.
            if request and request['method'] == 'GET' and result['http_status'] == 200:
                payload = json.loads(result['http_body'])
                payload['simulation'] = feedback
                result['http_body'] = json.dumps(payload, allow_nan=False)
            if request:
                exchange.complete(request, (result['http_status'], result['http_body']))
            calibration = result['encoder_edges_per_turn']
            for i, (motor, side) in enumerate(zip(motors, ('left', 'right'))):
                motor.setTorque(motor_torque(result[side+'_duty'], deltas[i]/(step/1000),
                                            config['assumed']['motor_max_torque'], free_speed, result.get(side+'_brake', False)))
    finally:
        for motor in motors:
            motor.setTorque(0)
        server.shutdown()
        server.server_close()
        firmware.close()


if __name__ == '__main__':
    main()
