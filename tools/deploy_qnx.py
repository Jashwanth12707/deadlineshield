"""Deploy the fixed DeadlineShield build via binary SSH. No SFTP or remote hash tool."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'build/automotive-x86_64-debug'
SDP = Path(os.environ.get('QNX_SDP', r'C:\Users\jashw\qnx800'))
READELF = SDP / 'host/win64/x86_64/usr/bin/ntox86_64-readelf.exe'
LIB = SDP / 'target/qnx/x86_64/usr/lib/libcrypto.so.3'
PROGRAMS = ('ds_brake ds_control ds_guard ds_infotainment ds_inject ds_launcher '
            'ds_plant ds_stability ds_task ds_telemetry test_plant_ipc').split()
SCRIPT = 'tests/test_launcher.sh'
CRYPTO = 'lib/libcrypto.so.3'
DEST = '/tmp/ds-demo'
SSH = ['ssh.exe', '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'MACs=hmac-sha2-256',
       '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=10',
       '-o', 'ServerAliveCountMax=3', 'root@192.168.56.104']


def digest(data):
    return hashlib.sha256(data).hexdigest()


def manifest(crypto):
    paths = {name: BUILD / name for name in PROGRAMS}
    paths[SCRIPT] = ROOT / 'src/qnx' / SCRIPT
    if crypto:
        paths[CRYPTO] = LIB
    files = {}
    for name, path in paths.items():
        data = path.read_bytes()
        if not data:
            raise ValueError(f'Empty local input: {path}')
        if name == SCRIPT:
            if b'\r' in data or not data.startswith(b'#!/bin/sh\n'):
                raise ValueError('Use an LF-only test_launcher.sh with a shell shebang')
            deps = 'shell'
        else:
            if data[:6] != b'\x7fELF\x02\x01' or data[18:20] != b'\x3e\x00':
                raise ValueError(f'Expected x86_64 ELF: {path}')
            report = subprocess.check_output([READELF, '-dl', path], text=True)
            if name == CRYPTO:
                if not re.search(r'SONAME.*\[libcrypto\.so\.3\]', report):
                    raise ValueError('Wrong QNX OpenSSL SONAME')
            elif '/usr/lib/ldqnx-64.so.2' not in report:
                raise ValueError(f'Unexpected QNX loader: {path}')
            deps = ' '.join(re.findall(r'NEEDED.*?\[(.*?)\]', report))
        print(f'{name:24} {len(data):8} {digest(data)}  {deps}')
        files[name] = data
    return files


def remote(command, data=b''):
    result = subprocess.run(SSH + ['set -e\numask 077\n' + command],
                            input=data, stdout=subprocess.PIPE)
    if result.returncode:
        raise RuntimeError(f'SSH or QNX command failed ({result.returncode})')
    return result.stdout


def directories(files, create=False):
    commands = []
    for directory in [DEST, DEST+'/tests'] + ([DEST+'/lib'] if CRYPTO in files else []):
        commands.append(f'test ! -L {directory}')
        if create:
            commands.append(f'if test ! -d {directory}; then mkdir {directory}; fi')
        commands.append(f'test -d {directory}')
    commands.append('cd ' + DEST)
    return '\n'.join(commands) + '\n'


def inspect(files, verify=False, create=False):
    # SSH stdout is a byte stream. Frame each nonempty file by its actual size.
    cmd = directories(files, create)
    for name in files:
        cmd += f"""test ! -L {name}
test ! -d {name}
if test -s {name}; then
    wc -c < {name}
    cat {name}
else
    echo 0
fi
"""
        if verify:
            flag = '-x' if name in PROGRAMS else '-r'
            cmd += f'test {flag} {name} || {{ echo "Failed test {flag} {name}" >&2; exit 1; }}\n'
    stream = remote(cmd)
    missing = []
    for name, data in files.items():
        line, sep, stream = stream.partition(b'\n')
        if not sep or not line.strip().isdigit():
            raise ValueError(f'Invalid SSH size header for {name}. Check shell startup output')
        size = int(line)
        received, stream = stream[:size], stream[size:]
        if not size and not verify:
            missing.append(name)
            print('Missing or empty:', name)
        elif len(received) != size or size != len(data) or digest(received) != digest(data):
            raise ValueError(f'{name}: remote bytes={size} SHA256={digest(received)}. '
                             'Mismatch. Refusing to replace existing file.')
        else:
            print('Verified', name, size, digest(received))
    if stream:
        raise ValueError('Extra bytes after SSH readback')
    return missing


def deploy(files):
    missing = inspect(files, create=True)
    if not missing:
        return
    stage = '.incoming-' + secrets.token_hex(12)
    print('Private staging directory:', DEST+'/'+stage, flush=True)
    prefix = directories(files)
    remote(prefix + f'mkdir {stage}')
    for name in missing:
        part = stage + '/' + Path(name).name + '.part'
        print('Staging', name, flush=True)
        copy = remote(prefix + f'test ! -L {stage}\ncat > {part}\ncat {part}', files[name])
        if len(copy) != len(files[name]) or digest(copy) != digest(files[name]):
            raise ValueError(f'Failed readback for {part}: {len(copy)} bytes')
    # All bytes verified before any rename. Never overwrite a nonempty destination.
    cmd = prefix + f'test ! -L {stage}\n'
    for name in missing:
        part = stage + '/' + Path(name).name + '.part'
        mode = '700' if name != CRYPTO else '600'
        cmd += f'test "$(wc -c < {part})" -eq {len(files[name])}\nchmod {mode} {part}\n'
    for name in missing:
        part = stage + '/' + Path(name).name + '.part'
        cmd += f'test ! -L {name}\ntest ! -d {name}\ntest ! -s {name}\nmv -f {part} {name}\n'
    remote(cmd + f'rmdir {stage}')


def check_loader(crypto):
    for name in PROGRAMS:
        prefix = 'LD_LIBRARY_PATH=/tmp/ds-demo/lib ' if crypto and name == 'ds_control' else ''
        yield f'echo "=== {name}"\n{prefix}ldd ./{name} 2>&1 || echo "ldd failed for {name}"'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['local', 'probe', 'deploy', 'verify'])
    parser.add_argument('--crypto', action='store_true', help='Include private QNX SDP libcrypto.so.3')
    args = parser.parse_args()
    if args.action == 'probe':
        print(remote("""uname -a
df -k /tmp || true
ls -ld /tmp /tmp/ds-demo /tmp/ds-demo/tests /tmp/ds-demo/test_plant_ipc || true
ls -l /proc/boot/libcrypto.so.3 /lib/libcrypto.so.3 /usr/lib/libcrypto.so.3 /tmp/ds-demo/lib/libcrypto.so.3 || true
ldd /tmp/ds-demo/ds_control 2>&1 || true
""").decode(errors='replace'))
        return
    files = manifest(args.crypto)
    if args.action == 'local':
        return
    if args.action == 'deploy':
        deploy(files)
    inspect(files, verify=True)
    report = remote(directories(files) + '\n'.join(check_loader(args.crypto))).decode(errors='replace')
    print(report)
    if re.search(r'not found|cannot|could not|no such|missing|failed|unresolved|unable|error', report, re.I):
        raise RuntimeError('Loader reported dependency errors')
    for name in PROGRAMS:
        marker = '=== '+name+'\n'
        if marker not in report:
            raise RuntimeError('Missing loader report for '+name)
        section = report.split(marker)[1].split('=== ')[0]
        if 'libc.so.6' not in section or (name == 'ds_control' and 'libcrypto.so.3' not in section):
            raise RuntimeError('Incomplete ldd output for '+name)
    print('All requested sizes and SHA-256 hashes match. Review ldd paths above.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as error:
        sys.exit(f'Deployment check failed: {error}')
