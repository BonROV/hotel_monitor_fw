"""Make esp_ipa's generated-config input list work in directories containing spaces.
Local, idempotent compatibility patch for the locked dependency; no global SDK edits.
"""
from pathlib import Path
import sys
p=Path(sys.argv[1])
if not p.exists():
 print('esp_ipa path patch: component absent; no patch required');raise SystemExit(0)
s=p.read_text(encoding='utf-8');old='        files = input.split()'
new="        files = [f.strip() for f in __import__('re').findall(r'.+?\\.json(?=\\s|$)', input)]"
if old in s:
 p.write_text(s.replace(old,new),encoding='utf-8');print('esp_ipa path patch applied')
elif 'files = [f.strip()' in s:print('esp_ipa path patch already applied')
else:
 print('esp_ipa input handling changed; review dependency before applying this patch',file=sys.stderr);raise SystemExit(1)
