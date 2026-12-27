"""Read-only inventory / generate serial-specific rules; never installs rules."""
import argparse
import json
from pathlib import Path
from companionbot_bringup.hardware_profile import load_profile, preflight, udev_rules


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--profile',type=Path,default=Path('hardware/pi5/profile.json'))
    cli.add_argument('--inventory',action='store_true')
    cli.add_argument('--udev-rules',action='store_true')
    args=cli.parse_args()
    profile=load_profile(args.profile)
    if args.udev_rules:
        print(udev_rules(profile),end='')
    else:
        result=preflight(profile,check_platform=not args.inventory,check_packages=not args.inventory)
        print(json.dumps(result,indent=2))
        if not args.inventory and not result['passed']:
            raise SystemExit(2)


if __name__=='__main__': main()
