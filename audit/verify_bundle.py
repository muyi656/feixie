from pathlib import Path
import hashlib
import json
import sys

root=Path(__file__).resolve().parent.parent
manifest=json.loads((root/'audit'/'file_manifest.json').read_text(encoding='utf-8'))
errors=[]
for entry in manifest['files']:
    path=root/entry['path']
    if not path.is_file():
        errors.append(entry['path']+': missing')
        continue
    data=path.read_bytes()
    if len(data)!=entry['bytes'] or hashlib.sha256(data).hexdigest()!=entry['sha256']:
        errors.append(entry['path']+': mismatch')
if errors:
    print('FAILED\n'+'\n'.join(errors))
    raise SystemExit(1)
print('OK: {} files verified'.format(len(manifest['files'])))
