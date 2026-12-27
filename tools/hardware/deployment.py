"""Pi deployment helpers: official apt package, version inventory, opt-in service.

Never installs a package, starts a service, or opens a hardware device itself.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import pwd
import re
import subprocess
import sys
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "models/minisegway/v1_hardware/build_run/deployment"


def versions():
    def run(argv):
        result = subprocess.run(argv, capture_output=True, text=True, check=False)
        return {"returncode": result.returncode, "stdout": result.stdout, "stderr": result.stderr}
    return {"python": sys.executable, "python_version": sys.version,
            "architecture": platform.machine(), "os_release": Path('/etc/os-release').read_text(),
            "pip": run([sys.executable, '-m', 'pip', '--version']),
            "python_packages": run([sys.executable, '-m', 'pip', 'freeze']),
            "apt_packages": run(['dpkg-query', '-W']),
            "upstream_lock_sha256": hashlib.sha256((ROOT/'hardware/pi5/upstream.lock.json').read_bytes()).hexdigest(),
            "git_head": run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD']),
            "git_status": run(['git', '-C', str(ROOT), 'status', '--short']),
            "hardware_verified": False}


def apt_source(output=OUTPUT):
    """Download only the official Ubuntu Noble package; record content SHA."""
    if platform.machine() not in ('aarch64', 'arm64'):
        raise ValueError('apt-source requires native ARM64; no host installation')
    output.mkdir(parents=True, exist_ok=True)
    request = urllib.request.Request('https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest',
                                     headers={'Accept': 'application/vnd.github+json', 'User-Agent': 'CompanionBot-deployment'})
    with urllib.request.urlopen(request, timeout=30) as response:
        release = json.load(response)
    tag = release['tag_name']
    if not re.fullmatch(r'[0-9]+\.[0-9]+\.[0-9]+', tag):
        raise ValueError('unexpected apt-source version')
    name = f'ros2-apt-source_{tag}.noble_all.deb'
    asset = next(item for item in release['assets'] if item['name'] == name)
    url = asset['browser_download_url']
    if url != f'https://github.com/ros-infrastructure/ros-apt-source/releases/download/{tag}/{name}':
        raise ValueError('unexpected upstream package URL')
    with urllib.request.urlopen(url, timeout=30) as response:
        data = response.read(4 * 1024 * 1024 + 1)
    if len(data) > 4 * 1024 * 1024 or not data.startswith(b'!<arch>\n'):
        raise ValueError('invalid or oversized Debian archive')
    digest = hashlib.sha256(data).hexdigest()
    if asset.get('digest') and asset['digest'] != 'sha256:' + digest:
        raise ValueError('upstream asset digest mismatch')
    (output/'ros2-apt-source.deb').write_bytes(data)
    (output/'apt_source.json').write_text(json.dumps({'url': url, 'tag': tag, 'sha256': digest,
        'asset_digest': asset.get('digest'), 'installed_by_this_tool': False}, indent=2)+'\n')
    print('Downloaded official package:', url, digest)


def service(profile, user):
    """Render a concrete service copy. Installation remains an operator action."""
    from companionbot_bringup.hardware_profile import load_profile
    load_profile(profile)
    pwd.getpwnam(user)
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*', user):
        raise ValueError('invalid service user')
    # systemd specifiers and shell metacharacters require independent escaping.
    # Reject them instead of producing a subtly executable template.
    for path in (ROOT, profile):
        if not re.fullmatch(r'/[A-Za-z0-9_./ -]+', str(path)):
            raise ValueError('service paths must use letters, digits, spaces, dot, dash, underscore')
    template = (ROOT/'hardware/pi5/companionbot-hardware.service.in').read_text()
    return template.replace('@ROOT@', str(ROOT)).replace('@PROFILE@', str(profile)).replace('@USER@', user)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    apt = commands.add_parser('apt-source')
    apt.add_argument('--output-dir', type=Path, default=OUTPUT)
    inventory = commands.add_parser('versions')
    inventory.add_argument('--output', type=Path, required=True)
    unit = commands.add_parser('service')
    unit.add_argument('--profile', type=Path, default=ROOT/'hardware/pi5/profile.json')
    unit.add_argument('--user', default=pwd.getpwuid(os.getuid()).pw_name)
    unit.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == 'apt-source':
            apt_source(args.output_dir)
            return
        if args.output.exists():
            raise ValueError('refuse to overwrite existing deployment evidence')
        text = (json.dumps(versions(), indent=2)+'\n' if args.command == 'versions'
                else service(args.profile.resolve(), args.user))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
        print(args.output)
    except (ValueError, KeyError, StopIteration) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
