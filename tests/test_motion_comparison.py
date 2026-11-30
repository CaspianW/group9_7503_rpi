import importlib.util
import json
from pathlib import Path
import pytest

spec=importlib.util.spec_from_file_location('compare_motion',Path(__file__).resolve().parents[1]/'scripts/compare_motion.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def write_run(root, map_hash='same',success=True):
    root.mkdir()
    physical=dict(success=success,elapsed_s=2.,delivered=['a','b','c','d'],wall_contacts=[],floor_touches=[],
        end_scan_count=1,static_map=dict(cells_sha256=map_hash),self_filter=dict(sha256='same-profile'))
    (root/'physical_result.json').write_text(json.dumps(physical))
    (root/'validation.json').write_text(json.dumps(dict(success=success)))
    (root/'mission_result.json').write_text(json.dumps(dict(events=[dict(state='DONE',time=2.)])))
    # One measurable 0.5 rad turn, followed by a straight reverse movement.
    rows=[dict(time=i*.2,**{'/odom':[0. if i<=5 else -(i-5)*.02,0.,min(i,5)*.1]}) for i in range(11)]
    (root/'motion_trace.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))


def test_comparison_measures_turns_and_requires_identical_map_and_profile(tmp_path):
    before,after=tmp_path/'before',tmp_path/'after'
    write_run(before);write_run(after)
    result=module.compare(before,after)
    assert result['before']['rotation_count']==1
    assert result['before']['absolute_yaw_rad']==pytest.approx(.5)
    assert result['before']['reverse_time_s']>0
    assert result['elapsed_reduction_percent']==0.
    p=after/'physical_result.json';d=json.loads(p.read_text());d['static_map']['cells_sha256']='different';p.write_text(json.dumps(d))
    with pytest.raises(ValueError,match='different map'):module.compare(before,after)


def test_incomplete_or_gapped_run_cannot_enter_performance_comparison(tmp_path):
    run=tmp_path/'run';write_run(run,success=False)
    with pytest.raises(ValueError,match='COMPLETE'):module.metrics(run)
    (run/'validation.json').write_text('{"success":true}')
    p=run/'physical_result.json';d=json.loads(p.read_text());d['success']=True;p.write_text(json.dumps(d))
    p=run/'motion_trace.jsonl';rows=p.read_text().splitlines();p.write_text('\n'.join([rows[0]]+rows[5:]))
    with pytest.raises(ValueError,match='gap'):module.metrics(run)
