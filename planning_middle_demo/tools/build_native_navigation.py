"""Build the optional grid kernels with an installed C compiler or Zig."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'planning_middle_demo'))
from interop.native_navigation import SOURCE,library_path

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cc',help='C compiler executable, including zig.exe')
args=parser.parse_args()
compiler=args.cc or shutil.which('zig') or shutil.which('clang') or shutil.which('gcc')
if not compiler:parser.error('C compiler unavailable; Python fallback remains active.')
output=library_path()
source_hash=hashlib.sha256(SOURCE.read_bytes()).hexdigest()
output.parent.mkdir(parents=True,exist_ok=True)
command=[compiler]
if Path(compiler).stem.lower()=='zig':command.append('cc')
command.extend(['-shared','-O3','-fno-fast-math','-ffp-contract=off','-std=c11',
    str(SOURCE),'-o',str(output)])
if sys.platform!='win32':command.extend(['-fPIC','-lm'])
subprocess.run(command,check=True,cwd=output.parent)
if hashlib.sha256(SOURCE.read_bytes()).hexdigest()!=source_hash:
    raise RuntimeError('Native source changed during compilation; rebuild before loading.')
manifest=dict(sha256=hashlib.sha256(output.read_bytes()).hexdigest(),
    source_sha256=source_hash,command=command,
    abi=1,compiler_version=subprocess.check_output([compiler,'version']
        if Path(compiler).stem.lower()=='zig' else [compiler,'--version'],text=True).strip())
output.with_suffix(output.suffix+'.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(output)
