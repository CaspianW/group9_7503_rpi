#!/usr/bin/env python3
"""Decode every frame and check full mapping coverage. Preserve raw metadata.

--repair-interrupted-encoder accepts ONLY a complete, independently decoded
recording whose original encoder exited 255 after a process-group SIGINT.
No video frames are changed, added or removed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def verify(folder, repair=False):
    report_path=folder/'mapping_report.json'
    report=json.loads(report_path.read_text())
    recording=json.loads((folder/'recording.json').read_text())
    survey=json.loads((folder/'survey.json').read_text())
    video=folder/'mapping.mp4'
    probe=subprocess.run(['ffprobe','-v','error','-count_frames','-select_streams','v:0',
        '-show_entries','stream=nb_read_frames,width,height,r_frame_rate,duration','-of','json',str(video)],
        check=True,capture_output=True,text=True)
    stream=json.loads(probe.stdout)['streams'][0]
    decoded=subprocess.run(['ffmpeg','-v','error','-i',str(video),'-f','null','-'],capture_output=True,text=True,check=True)
    assert not decoded.stderr.strip(), decoded.stderr
    assert int(stream['nb_read_frames'])==recording['frames']
    assert (stream['width'],stream['height'],stream['r_frame_rate'])==(1280,720,'10/1')
    assert abs(float(stream['duration'])-recording['frames']/10)<.01
    starts=[e['time'] for e in recording['events'] if e['state']=='START']
    ends=[e['time'] for e in recording['events'] if e['state']=='DONE']
    assert len(starts)==len(ends)==1
    assert recording['first_ros_stamp']<=starts[0]<=ends[0]<=recording['last_ros_stamp']
    assert survey['success']
    assert report['coverage']['known_fraction']>=.97 and report['coverage']['free_fraction']>=.90
    assert report['saved_map_coverage']['known_fraction']>=.97 and report['saved_map_coverage']['free_fraction']>=.90
    assert len([e for e in survey['events'] if e['event']=='WAYPOINT'])==next(e['waypoints'] for e in survey['events'] if e['event']=='SURVEY')
    for name,digest in report['files'].items():
        assert hashlib.sha256((folder/name).read_bytes()).hexdigest()==digest,name
    result=dict(success=True,decoded_frames=int(stream['nb_read_frames']),duration_s=float(stream['duration']),
        decoder_exit_code=decoded.returncode,sha256=hashlib.sha256(video.read_bytes()).hexdigest(),
        first_ros_stamp=recording['first_ros_stamp'],last_ros_stamp=recording['last_ros_stamp'],
        start_event=starts[0],done_event=ends[0],original_encoder_exit_code=recording['encoder_exit_code'])
    if not recording['complete']:
        assert repair and recording['encoder_exit_code']==255
        assert report.get('recording_error')=='Full mapping recording missing or incomplete'
        assert 'error' not in report
        for name in ('recording','mapping_report'):
            original=folder/(name+'.original.json')
            if original.exists():raise RuntimeError('Original metadata already preserved: '+str(original))
            shutil.copy2(folder/(name+'.json'),original)
        recording.update(complete=True,original_complete=False,
            recovery='Process-group SIGINT exit 255; every original frame decoded and START/DONE coverage verified',
            verification=result)
        report.update(success=True,recording=recording,recording_recovery=recording['recovery'])
        report.pop('recording_error')
        (folder/'recording.json').write_text(json.dumps(recording,indent=2))
        report_path.write_text(json.dumps(report,indent=2))
    (folder/'video_check.json').write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--repair-interrupted-encoder',action='store_true')
    args=parser.parse_args()
    print(json.dumps(verify(args.folder,args.repair_interrupted_encoder),indent=2))
