#!/usr/bin/env python3
"""Run the real mapper in Gazebo with deterministic extra collision geometry."""
import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import auto_map

SCENARIOS = {
    'baseline': [],
    'rotation_obstacle': [(.412, 1.212, .012, .012)],
    'blocked_corridor': [(.58, 1., .06, 2.)],
    'detour': [(1.5, 1., .15, .45)],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=SCENARIOS)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    original = auto_map.empty_world

    def world(source, destination):
        original(source, destination)
        root_dir = Path(__file__).resolve().parents[1]
        files = list((root_dir/'ros2_ws/src/jar_navigation/jar_navigation').glob('*.py'))
        files += [Path(__file__), root_dir/'scripts/auto_map.py']
        Path(destination).with_name('source_manifest.json').write_text(json.dumps({
            str(p.relative_to(root_dir)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in files}, indent=2))
        tree = ET.parse(destination)
        root = tree.getroot().find('world')
        for index, (x, y, sx, sy) in enumerate(SCENARIOS[args.scenario]):
            model = ET.SubElement(root, 'model', name=f'test_obstacle_{index}')
            ET.SubElement(model, 'static').text = 'true'
            ET.SubElement(model, 'pose').text = f'{x} {y} .15 0 0 0'
            link = ET.SubElement(model, 'link', name='body')
            for kind in ('collision', 'visual'):
                item = ET.SubElement(link, kind, name=kind)
                box = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
                ET.SubElement(box, 'size').text = f'{sx} {sy} .3'
        tree.write(destination, encoding='utf-8', xml_declaration=True)

    auto_map.empty_world = world
    sys.argv = [sys.argv[0], '--mode', 'sim', '--output', args.output]
    result = auto_map.main()
    Path(args.output, 'scenario.json').write_text(json.dumps({
        'scenario': args.scenario, 'obstacles': SCENARIOS[args.scenario],
        'exit_code': result, 'note': 'Task completion is separate from safe-stop acceptance.'}, indent=2))
    return result


if __name__ == '__main__':
    raise SystemExit(main())
