"""Shared two-line calibration GIF header. Keep diagnostics in telemetry files."""
from PIL import ImageDraw, ImageFont


def label_frame(frame, map_name, simulation_time, playback_multiplier, robot_state):
    draw = ImageDraw.Draw(frame)
    font = ImageFont.load_default(size=18)
    draw.rectangle((0, 0, frame.width, 58), fill='#202a35')
    draw.text((10, 5), f'{map_name} | Simulation time: {simulation_time:.1f} s | {playback_multiplier:g}x playback',
              font=font, fill='white')
    draw.text((10, 32), f'State: {robot_state}', font=font, fill='white')
