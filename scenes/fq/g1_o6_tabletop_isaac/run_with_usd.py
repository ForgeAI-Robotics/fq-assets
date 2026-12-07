"""Run a USD utility with the libraries shipped in the pip Isaac Sim install."""
import importlib.util
import os
from pathlib import Path
import sys

if len(sys.argv) < 2:
    raise SystemExit('Usage: python run_with_usd.py assemble_scene.py')
spec = importlib.util.find_spec('isaacsim')
if spec is None or spec.origin is None:
    raise SystemExit('Use the Python environment containing Isaac Sim 5.1.')
package = Path(spec.origin).parent
libraries = sorted((package / 'extscache').glob('omni.usd.libs-*'))
if not libraries:
    raise SystemExit('Isaac Sim USD libraries are missing; install its extension cache.')
env = os.environ.copy()
env['PYTHONDONTWRITEBYTECODE'] = '1'
env['PYTHONPATH'] = str(libraries[-1]) + os.pathsep + env.get('PYTHONPATH', '')
env['LD_LIBRARY_PATH'] = os.pathsep.join(
    [str(libraries[-1] / 'bin'), str(Path(sys.prefix) / 'lib'), env.get('LD_LIBRARY_PATH', '')])
os.execve(sys.executable, [sys.executable, *sys.argv[1:]], env)
