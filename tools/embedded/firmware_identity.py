"""Read-only firmware identity over UART; stop the bridge before opening."""
import argparse
import fcntl
import json
from pathlib import Path
import termios
import time
from companionbot_control.runtime.embedded_link import EmbeddedFrame, EmbeddedParser


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--device',default='/dev/companionbot/mcu')
    cli.add_argument('--manifest',type=Path,help='require exact identity match to this release_manifest.json')
    args=cli.parse_args();expected=None
    if args.manifest: expected=json.loads(args.manifest.read_text())['firmware_identity']
    import serial
    parser=EmbeddedParser();session=None;requested=False;deadline=time.monotonic()+3.
    with serial.Serial(args.device,921600,timeout=.05,exclusive=True) as port:
        fcntl.ioctl(port.fileno(),termios.TIOCEXCL)
        while time.monotonic()<deadline:
            for frame in parser.feed(port.read(4096)):
                if frame.kind==128:
                    if session is not None and session!=frame.session_id: raise RuntimeError('MCU reboot during identity read')
                    session=frame.session_id
                    if not requested:
                        port.write(EmbeddedFrame(8,session,0,frame.control_tick).to_wire());requested=True
                elif frame.kind==132 and frame.session_id==session:
                    identity=frame.payload.rstrip(b'\0').decode('ascii')
                    matched=expected==identity if expected is not None else None
                    print(json.dumps(dict(session=session,identity=identity,manifest_match=matched)))
                    if matched is False: raise SystemExit('Firmware identity differs from the selected release')
                    return
    raise SystemExit('MCU status/identity unavailable; no firmware match confirmed')


if __name__=='__main__':main()
