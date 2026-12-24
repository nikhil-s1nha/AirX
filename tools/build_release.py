#!/usr/bin/env python3
"""Compile, never upload. Arduino CLI must have the pinned cores/libraries installed."""
import argparse
import shutil
import subprocess
from pathlib import Path

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--cli',default='arduino-cli');p.add_argument('--config');p.add_argument('--target',choices=['all','mkr-arm','mkr-stand','xiao-c6','xiao-c3'],default='all');args=p.parse_args()
cli=[args.cli]+(['--config-file',args.config] if args.config else [])
subprocess.run(['python3',str(root/'tools/sync_firmware.py'),'--check'],check=True)
subprocess.run(['python3',str(root/'tools/embed_torque_panel.py')],check=True)
targets={
 'mkr-arm':('arduino:samd:mkrzero',root/'mkr_stand_arduino',['--build-property','compiler.cpp.extra_flags=-DREQUIRE_ARM_SWITCH=1']),
 'mkr-stand':('arduino:samd:mkrzero',root/'mkr_stand_arduino',['--build-property','compiler.cpp.extra_flags=-DREQUIRE_ARM_SWITCH=0']),
 'xiao-c6':('esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc',root/'xiao_bridge',[]),
 'xiao-c3':('esp32:esp32:XIAO_ESP32C3',root/'xiao_bridge',[])
}
for name,(board,sketch,extra) in targets.items():
 if args.target not in ['all',name]:continue
 dest=root/'build'/name;dest.mkdir(parents=True,exist_ok=True)
 subprocess.run(cli+['compile','--fqbn',board,'--output-dir',str(dest)]+extra+[str(sketch)],check=True)
 print('Built',name,'at',dest)
