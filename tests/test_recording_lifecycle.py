"""Exercise recorder/encoder shutdown with a real ffmpeg subprocess."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import pytest

ROOT=Path(__file__).resolve().parents[1]
pytestmark=pytest.mark.skipif(os.name!='posix' or not shutil.which('ffmpeg'),reason='POSIX ffmpeg lifecycle test')


def test_stop_recorder_leader_allows_encoder_to_drain_all_frames(tmp_path):
    spec=importlib.util.spec_from_file_location('mapping_orchestrator',ROOT/'scripts/auto_map.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    # Synthetic pixels test shutdown only; never used as task/video evidence.
    code=r'''
import json,signal,subprocess,sys,time
from pathlib import Path
out=Path(sys.argv[1]);stop=[False]
signal.signal(signal.SIGINT,lambda *_:stop.__setitem__(0,True))
p=subprocess.Popen(['ffmpeg','-v','error','-f','rawvideo','-pixel_format','rgb24','-video_size','16x16','-framerate','10','-i','pipe:0','-c:v','libx264','-y',str(out/'test.mp4')],stdin=subprocess.PIPE)
for i in range(6):p.stdin.write(bytes([i*30,0,0])*256)
p.stdin.flush();(out/'ready').write_text('ready')
while not stop[0]:time.sleep(.01)
p.stdin.close();result=p.wait(timeout=20)
(out/'encoder.json').write_text(json.dumps({'exit':result}))
sys.exit(result)
'''
    proc=subprocess.Popen([sys.executable,'-c',code,str(tmp_path)],start_new_session=True)
    try:
        deadline=time.monotonic()+10
        while not (tmp_path/'ready').exists():
            assert proc.poll() is None
            assert time.monotonic()<deadline
            time.sleep(.02)
        module.stop_process(proc,leader_only=True)
        assert proc.returncode==0
        assert json.loads((tmp_path/'encoder.json').read_text())['exit']==0
        probe=subprocess.run(['ffprobe','-v','error','-count_frames','-select_streams','v:0',
            '-show_entries','stream=nb_read_frames','-of','json',str(tmp_path/'test.mp4')],check=True,capture_output=True,text=True)
        assert int(json.loads(probe.stdout)['streams'][0]['nb_read_frames'])==6
    finally:
        if proc.poll() is None:module.stop_process(proc)
