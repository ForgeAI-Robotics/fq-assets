"""Restore the hash-checked USD payload; no robot/network access."""
from pathlib import Path
import gzip,hashlib,json,os,tempfile
ROOT=Path(__file__).resolve().parent

def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()

def prepare():
 m=json.loads((ROOT/'manifest.json').read_text());target=ROOT/'robot.usdc'
 for rel,digest in m['files'].items():
  if rel=='robot.usdc':continue
  assert sha(ROOT/rel)==digest,f'Checksum mismatch: {rel}; run git lfs pull'
 if target.exists() and sha(target)==m['files']['robot.usdc']:return target
 spec=m['compressed_payload'];size=0
 with tempfile.NamedTemporaryFile(dir=ROOT,delete=False) as out:
  tmp=Path(out.name)
  try:
   with gzip.open(ROOT/spec['archive'],'rb') as inp:
    while b:=inp.read(1024*1024):
     size+=len(b)
     if size>spec['bytes']:raise ValueError('Payload exceeds expected size')
     out.write(b)
   out.close()
   assert size==spec['bytes'] and sha(tmp)==spec['sha256']
   os.replace(tmp,target)
  finally:
   if tmp.exists():tmp.unlink()
 return target
if __name__=='__main__':print(prepare())
