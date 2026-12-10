from pathlib import Path
import os,subprocess
root=Path(__file__).resolve().parents[2]
out=Path(os.environ.get('MTRX_BUILD_DIR',str(root/'build')))/'v31_capture'
out.mkdir(parents=True,exist_ok=True)
cmd=['verilator','--cc','--exe','--build','-j','4','--assert','--top-module','card_maze','--Mdir',str(out),
     '-GPREPLACED=1','-GSETTLED_CAPTURE=1','-GCLKS_PER_MS=1','-GAXLE_ADVANCE_MS=1','-GWAIT_ADVANCE_MS=1',
     '-GTURN_MIN_MS=1','-GTURN_MAX_MS=1200','-GSETTLE_MS=20','-GTRIM_PULSE_MS=8',
     str(root/'board/rtl/explorer.sv'),str(root/'board/tb/test_v31_capture.cpp')]
subprocess.run(cmd,cwd=root,check=True)
subprocess.run([str(out/'Vcard_maze')],cwd=root,check=True)
