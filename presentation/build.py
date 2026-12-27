#!/usr/bin/env python3
"""Put the images and the run data inside one self-contained presentation.html."""
import base64, mimetypes, pathlib, re

root = pathlib.Path(__file__).resolve().parent
html = (root / 'template.html').read_text()

def embed(match):
    path = root / 'media' / match[1]
    kind = mimetypes.guess_type(path.name)[0]
    return f'data:{kind};base64,' + base64.b64encode(path.read_bytes()).decode()

html = re.sub(r'\{\{([\w.]+\.(?:png|jpg|gif))\}\}', embed, html)
html = html.replace('{{DATA}}', (root / 'data.json').read_text())
(root / 'presentation.html').write_text(html)
print(f'presentation.html  {len(html) / 1e6:.1f} MB')
