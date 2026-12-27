"""Verify release artifacts and print an ST-LINK/OpenOCD command; --execute flashes."""
import argparse
from pathlib import Path
import shlex
import subprocess
from firmware_manifest import verify


def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--build-dir',type=Path,required=True)
    cli.add_argument('--execute',action='store_true');args=cli.parse_args();verify(args.build_dir)
    elf=(args.build_dir/'companionbot_g474.elf').resolve()
    if any(x in str(elf) for x in '{}\n\r'): raise ValueError('Unsupported Tcl path characters')
    command=['openocd','-f','interface/stlink.cfg','-f','target/stm32g4x.cfg','-c',f'program {{{elf}}} verify reset exit']
    print(shlex.join(command),flush=True)
    if args.execute: subprocess.run(command,check=True)


if __name__=='__main__':main()
