"""Exercise rejected angles, stable compaction, scan wrap and uncompressed times."""
import os
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as E
root=Path(__file__).resolve().parent
world=E.parse(root/'query_validation.world')
w=world.getroot().find('world')
for model in list(w.findall('model')):
    if model.get('name')!='room' and not model.get('name','').startswith('lidar'): w.remove(model)
E.SubElement(world.find(".//model[@name='room']/link/collision/geometry/mesh"),'scale').text='10 10 10'
for uri in world.findall('.//mesh/uri'): uri.text=(root/'query_room.stl').as_uri()
for plugin in world.findall('.//plugin'):
    plugin.find('csv_file_name').text='../tests/filter_pattern.csv'
    plugin.find('samples').text='7'
    plugin.find('downsample').text='1'
with tempfile.TemporaryDirectory(prefix='mid360-filter-') as directory:
    path=Path(directory)/'world.sdf'
    world.write(path)
    os.environ.update(MID360_TEST_WORLD=str(path),MID360_FILTER_PATTERN='1',MID360_FAR_GEOMETRY='1')
    os.environ.pop('MID360_VALIDATE_DYNAMIC',None)
    runpy.run_path(str(root/'pipeline_smoke.py'),run_name='__main__')
log=Path('/tmp/mid360-gzserver.log').read_text()
assert 'ODE validation passed' in log and 'query validation failed' not in log
print('Angle filtering, scan wrap, compaction and timing passed')
