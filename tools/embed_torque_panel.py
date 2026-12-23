#!/usr/bin/env python3
from pathlib import Path
root=Path(__file__).resolve().parents[1]
path=root/'xiao_bridge/xiao_bridge.ino'
s=path.read_text()
html=(root/'host/torque_controls.html').read_text()
js=(root/'host/torque_controls.js').read_text()
if '<!-- TORQUE-PANEL-BEGIN -->' in s:
    a=s.index('<!-- TORQUE-PANEL-BEGIN -->');b=s.index('<!-- TORQUE-PANEL-END -->',a)+len('<!-- TORQUE-PANEL-END -->')
    s=s[:a]+html.rstrip()+s[b:]
else:
    anchor='<section class="card">\n <h2>Stabilizer (gyro'
    assert s.count(anchor)==1;s=s.replace(anchor,html+'\n'+anchor)
if '// TORQUE-SCRIPT-BEGIN' in s:
    a=s.index('// TORQUE-SCRIPT-BEGIN');b=s.index('// TORQUE-SCRIPT-END',a)+len('// TORQUE-SCRIPT-END')
    s=s[:a]+js.rstrip()+s[b:]
else:
    anchor="$('stop').onclick = stop;"
    assert s.count(anchor)==2
    s=s.replace(anchor,js+'\n'+anchor,1)
path.write_text(s)
print('Torque tuning panel embedded.')
