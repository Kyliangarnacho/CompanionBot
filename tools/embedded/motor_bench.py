"""Explicit maintenance UART tool. Stop the formal app/bridge before opening.

This is not a navigation entry. The MCU additionally requires a qualified bench
configuration, PC9 high at boot, an intact interlock and a fresh physical arm
edge held for the entire pulse. It never arms the normal control core.
"""
import argparse
import fcntl
import json
import math
from pathlib import Path
import struct
import termios
import time

from companionbot_control.runtime.embedded_link import EmbeddedFrame, EmbeddedParser, decode_status, decode_sensor_status


def pulse_request(session, tick, side, duty, duration_ms):
    if side not in (0, 1) or not math.isfinite(duty) or not .001 <= abs(duty) <= .1 or not 1 <= duration_ms <= 1000:
        raise ValueError("one wheel, .1%..10% duty, 1..1000ms only")
    return EmbeddedFrame(7, session, tick + 1, tick + 100, struct.pack('<IIfI', 1, side, duty, duration_ms))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--device', default='/dev/companionbot/mcu')
    cli.add_argument('--side', choices=('left', 'right'), required=True)
    cli.add_argument('--duty', type=float, default=.05, help='electrical PH/EN duty; not Nm or wheel velocity')
    cli.add_argument('--duration-ms', type=int, default=500)
    cli.add_argument('--fixture-secured', action='store_true', help='confirm wheels suspended, chassis restrained, people clear')
    cli.add_argument('--output', type=Path, required=True)
    args = cli.parse_args()
    if not args.fixture_secured: cli.error('requires --fixture-secured after securing a protected stand')
    side = ('left', 'right').index(args.side)
    pulse_request(1, 1, side, args.duty, args.duration_ms)  # validate before opening a device
    import serial
    rows = []; session = None; tick = 0; completed = False; sent = False
    if args.output.exists(): cli.error('--output already exists; preserve the previous result')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with serial.Serial(args.device, 921600, timeout=.05, exclusive=True) as port:
            # Linux exclusive mode also prevents a subsequent bridge open.
            fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            parser = EmbeddedParser(); deadline = time.monotonic() + 3.; status = sensor = None
            while time.monotonic() < deadline and (status is None or sensor is None):
                for frame in parser.feed(port.read(4096)):
                    if frame.kind == 128:
                        status = decode_status(frame); session = frame.session_id; tick = frame.control_tick
                        if sensor and sensor['session_id'] != session: sensor = None
                    elif frame.kind == 129:
                        if session is not None and frame.session_id == session and abs(frame.control_tick-tick)<=10:
                            sensor = decode_sensor_status(frame)
            if status is None or sensor is None: raise RuntimeError('MCU status/sensor unavailable')
            if status['armed']: raise RuntimeError('normal control is armed; refuse maintenance')
            flags = sensor['flags']
            if sensor['board_faults'] & ~128 or (flags & (128|256|4096)) != (128|256|4096):
                raise RuntimeError('raw sensors, driver or interlock unhealthy: '+str(sensor['board_faults']))
            if not math.isfinite(sensor['bus_voltage_v']) or not 11.8 <= sensor['bus_voltage_v'] <= 15.2:
                raise RuntimeError('motor bus outside the configured 11.8..15.2V range')
            if (flags & (512|1024)) != (512|1024):
                raise RuntimeError('MCU lacks bench qualification or PC9 maintenance boot; output remains inhibited')
            if flags & 2048: raise RuntimeError('release physical arm before requesting the pulse')
            rows.append({'event': 'request', 'status': status, 'sensor': sensor})
            port.write(pulse_request(session, tick, side, args.duty, args.duration_ms).to_wire()); sent = True
            print('Pulse pending for at most 5 seconds. Press and hold the physical arm button; release stops output.', flush=True)
            deadline = time.monotonic() + 7.
            try:
                while time.monotonic() < deadline:
                    for frame in parser.feed(port.read(4096)):
                        if frame.session_id != session: raise RuntimeError('MCU reboot/session changed; restart checks')
                        tick = max(tick, frame.control_tick)
                        if frame.kind == 131 and len(frame.payload) == 32:
                            schema, result, state, remaining, faults, flags, duty, side = struct.unpack('<6IfI', frame.payload)
                            row = dict(event='maintenance_status', schema=schema, result=result, state=state,
                                       remaining_ms=remaining, board_faults=faults, flags=flags, duty=duty, side=side)
                            rows.append(row); print(json.dumps(row), flush=True)
                            if result: raise RuntimeError('MCU rejected/aborted maintenance pulse')
                            if state == 3: completed = True; return
                            if state == 4: raise RuntimeError('MCU aborted maintenance pulse')
                        elif frame.kind == 129: rows.append({'event':'sensor', 'data':decode_sensor_status(frame)})
                raise RuntimeError('maintenance response timed out; MCU local deadline still limits output')
            finally:
                if sent:
                    port.write(EmbeddedFrame(7, session, tick+2, tick+100, struct.pack('<IIfI',1,2,0.,0)).to_wire())
                    port.flush()
    finally:
        args.output.write_text(json.dumps({'scope':'real UART if attached; execution acceptance is not torque calibration',
                                          'completed':completed,'HARDWARE_VERIFIED':False,'events':rows}, indent=2, allow_nan=True)+'\n')


if __name__ == '__main__':
    main()
