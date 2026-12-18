"""Package the 240-pose operator launcher without checking in site addresses."""
import argparse
import base64
import hashlib
import io
from pathlib import Path
import re
import tarfile

BASE = Path(__file__).resolve().parent
SOURCE = BASE / 'onekey240'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def collect(target):
    files = {}
    for path in sorted(SOURCE.rglob('*')):
        if not path.is_file() or '__pycache__' in path.parts:
            continue
        name = path.relative_to(SOURCE).as_posix()
        if name == 'SHA256SUMS':
            continue
        data = path.read_bytes()
        if name == 'README.md':
            data = data.replace(b'@SSH_TARGET@', target.encode())
        elif name == 'absolute-target.patch':
            # Restore the unified diff context marker for empty lines on export.
            data = b''.join(b' \n' if line == b'\n' else line for line in data.splitlines(True))
        files[name] = data
    files['SHA256SUMS'] = ''.join(f'{digest(data)}  {name}\n' for name, data in files.items()).encode()
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', required=True, help='SSH user@host')
    parser.add_argument('--hostname', required=True, help='Expected hostname on the IPC')
    parser.add_argument('--output', type=Path, default=BASE / 'LA77-240.sh')
    args = parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_-]*@[a-zA-Z0-9][a-zA-Z0-9.-]*', args.target):
        parser.error('Expected a user@host without credentials or options')
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.-]*', args.hostname):
        parser.error('Invalid IPC hostname')
    files = collect(args.target)
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as archive:
        for name, data in files.items():
            item = tarfile.TarInfo(name)
            item.size = len(data)
            item.mode = 0o755 if name == 'go' else 0o644
            archive.addfile(item, io.BytesIO(data))
    payload = buffer.getvalue()
    template = (BASE / 'launcher.sh.in').read_text()
    for key, value in {
        'HOSTNAME': args.hostname, 'SSH_TARGET': args.target, 'USER': args.target.split('@')[0],
        'PAYLOAD': base64.b64encode(payload).decode(), 'ARCHIVE': digest(payload),
        'SEAL': digest(files['SHA256SUMS']),
    }.items():
        template = template.replace('@' + key + '@', value)
    with args.output.open('x') as stream:
        stream.write(template)
    args.output.chmod(0o755)
    print(args.output, digest(args.output.read_bytes()))


if __name__ == '__main__':
    main()
