"""Compare private ODE queries with original queries, including dynamic changes.
Run after sourcing ROS and the built workspace. Uses the smoke test's local ports.
"""
import os
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as E
root = Path(__file__).resolve().parent
world = E.parse(root / 'query_validation.world')
world.find(".//model[@name='sphere']/static").text='false'
E.SubElement(world.find(".//model[@name='sphere']/link"),'gravity').text='false'
world.find(".//model[@name='lidar2']/link/sensor/plugin/visualize").text='true'
for uri in world.findall('.//mesh/uri'):
    uri.text = (root / 'query_room.stl').as_uri()
with tempfile.TemporaryDirectory(prefix='mid360-validation-') as directory:
    path = Path(directory) / 'world.sdf'
    world.write(path)
    os.environ.update(MID360_TEST_WORLD=str(path), MID360_DOWNSAMPLE='2', MID360_VALIDATE_DYNAMIC='1')
    runpy.run_path(str(root / 'pipeline_smoke.py'), run_name='__main__')
log = Path('/tmp/mid360-gzserver.log').read_text()
assert 'ODE validation passed' in log
assert 'query validation failed' not in log
assert 'uses serial ODE' not in log
print('Private ODE/reference comparisons passed without serial fallback')
