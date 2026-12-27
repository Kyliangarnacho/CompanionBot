"""Write/check build identity and file hashes; no device access or qualification."""
import argparse
import hashlib
import json
import re
from pathlib import Path
import subprocess
import shutil

ROOT = Path(__file__).resolve().parents[2]


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def create(build, calibration):
    binary = (build/'companionbot_g474.bin').read_bytes()
    start = binary.index(b'CompanionBot-v1-build-run-r1;')
    identity = binary[start:binary.index(b'\0', start)].decode('ascii')
    if 'calibration-sha256='+sha(calibration) not in identity:
        raise ValueError('built identity does not match selected calibration header')
    cfg = calibration.read_text()
    (build/"calibration.h").write_bytes(calibration.read_bytes())
    license_sources = {
        'ST_HAL_BSD3.txt': ROOT/'.venv/embedded/upstream/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/LICENSE.md',
        'CMSIS_APACHE2.txt': ROOT/'.venv/embedded/upstream/STM32CubeG4/Drivers/CMSIS/Device/ST/STM32G4xx/License.md',
        'ST_TEMPLATES.txt': ROOT/'.venv/embedded/upstream/STM32CubeG4/Projects/NUCLEO-G474RE/Templates/LICENSE.md',
        'ST_LSM6DSOX_BSD3.txt': ROOT/'.venv/embedded/upstream/lsm6dsox-pid/LICENSE',
    }
    (build/'licenses').mkdir(exist_ok=True)
    for name, source in license_sources.items(): (build/'licenses'/name).write_bytes(source.read_bytes())
    compiler_files=list((build/'CMakeFiles').glob('*/CMakeCCompiler.cmake'))
    if len(compiler_files)!=1: raise ValueError('Cannot identify the actual CMake C compiler')
    compiler=re.search(r'set\(CMAKE_C_COMPILER "([^"]+)"\)',compiler_files[0].read_text()).group(1)
    return {'schema_version':1, 'firmware_identity':identity, 'calibration_header':'calibration.h', 'calibration_source':str(calibration.resolve()),
            'calibration_sha256':sha(calibration), 'HARDWARE_VERIFIED':False,
            'qualifications':{key:('#define CB_HW_'+key+' 1\n') in cfg for key in
                              ('CALIBRATION_ACCEPTED','LQR_QUALIFIED','BENCH_QUALIFIED')},
            'files':{name:sha(build/name) for name in ('companionbot_g474.elf','companionbot_g474.bin','companionbot_g474.hex','companionbot_g474.map')},
            'upstream_locks':{str(p.relative_to(ROOT)):sha(p) for p in
                              (ROOT/'firmware/upstream.lock.json',ROOT/'firmware/imu.upstream.lock.json')},
            'licenses':{name:sha(build/'licenses'/name) for name in license_sources},
            'compiler':subprocess.check_output([compiler,'--version'], text=True).splitlines()[0],
            'physical_tests_performed':False}


def verify(build):
    manifest=json.loads((build/'release_manifest.json').read_text())
    for name, expected in manifest['files'].items():
        if Path(name).name!=name or sha(build/name)!=expected: raise ValueError('artifact mismatch: '+name)
    if sha(build/manifest['calibration_header'])!=manifest['calibration_sha256']:
        raise ValueError('calibration header changed after build')
    for name, expected in manifest['licenses'].items():
        if Path(name).name!=name or sha(build/'licenses'/name)!=expected: raise ValueError('license mismatch: '+name)
    print(json.dumps({'verified':True,'identity':manifest['firmware_identity'],'qualifications':manifest['qualifications']}))
    return manifest


def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--build-dir',type=Path,required=True)
    cli.add_argument('--calibration',type=Path);cli.add_argument('--check',action='store_true')
    cli.add_argument('--release-dir',type=Path,help='copy the verified release into a new standalone directory')
    args=cli.parse_args()
    if args.check: verify(args.build_dir)
    else:
        if not args.calibration: cli.error('--calibration is required when creating a manifest')
        data=create(args.build_dir,args.calibration)
        (args.build_dir/'release_manifest.json').write_text(json.dumps(data,indent=2)+'\n');print(data['firmware_identity'])
    if args.release_dir:
        manifest=verify(args.build_dir); args.release_dir.mkdir(parents=True,exist_ok=False)
        for name in (*manifest['files'],'release_manifest.json','calibration.h'):
            shutil.copyfile(args.build_dir/name,args.release_dir/name)
        shutil.copytree(args.build_dir/'licenses',args.release_dir/'licenses')
        verify(args.release_dir)


if __name__=='__main__':main()
