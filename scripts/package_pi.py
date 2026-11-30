#!/usr/bin/env python3
"""Build a source + matched firmware deployment archive, excluding local runs."""
import argparse
import hashlib
import io
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[1]


def package(output):
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    files = []
    for folder in ('ros2_ws/src','scripts','tests','docs','validation/pi_session_20261124','firmware/v8_s3/dist',
                   'firmware/v8_s3/yahboom_robot_arduino'):
        files += [p for p in (ROOT/folder).rglob('*') if p.is_file() and not p.is_symlink()
                  and '__pycache__' not in p.parts and p.suffix != '.pyc']
    files += list(ROOT.glob('*.sh'))
    files += [ROOT/p for p in ('README.md','AGENTS.md','START_HERE_ZH.md','firmware/v8_s3/README.md')]
    manifest = ''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.relative_to(ROOT).as_posix()+'\n'
                       for p in sorted(set(files)))
    with tarfile.open(output,'w:gz') as archive:
        for p in sorted(set(files)):
            info = archive.gettarinfo(str(p), arcname='JackandRos_Slam/'+p.relative_to(ROOT).as_posix())
            info.uid=info.gid=0;info.uname=info.gname=''
            info.mode=0o755 if p.suffix=='.sh' else 0o644
            with p.open('rb') as stream: archive.addfile(info,stream)
        raw=manifest.encode()
        info=tarfile.TarInfo('JackandRos_Slam/SHA256SUMS');info.size=len(raw);info.mode=0o644
        archive.addfile(info,io.BytesIO(raw))
    digest=hashlib.sha256(output.read_bytes()).hexdigest()
    output.with_suffix(output.suffix+'.sha256').write_text(digest+'  '+output.name+'\n')
    print(str(output),len(set(files)),'files',output.stat().st_size,'bytes',digest)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'dist/JackandRos_pi_20261124.tar.gz')
    package(parser.parse_args().output)
