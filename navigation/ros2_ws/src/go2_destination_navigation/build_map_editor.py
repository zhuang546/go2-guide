"""Build the self-contained manual editor. Uses only the Python standard library."""
from pathlib import Path
import base64
import json
import shutil

ROOT = Path(__file__).resolve().parent


def main():
    config = json.loads((ROOT / 'config' / 'destinations.json').read_text(encoding='utf8'))
    pgm = (ROOT / 'config' / config['map']['image']).resolve()
    tokens = ' '.join(line.split('#')[0] for line in pgm.read_text().splitlines()).split()
    assert tokens[0] == 'P2' and int(tokens[3]) == 255
    width, height = map(int, tokens[1:3])
    pixels = list(map(int, tokens[4:]))
    assert len(pixels) == width * height
    original_core = ROOT.parent / 'route_planner' / 'planner.js'
    if original_core.exists():
        shutil.copy2(original_core, ROOT / 'planner_core.js')
    template = (ROOT / 'map_editor.template.html').read_text(encoding='utf8')
    replacements = {
        '__MAP_IMAGE__': 'data:image/png;base64,' + base64.b64encode((ROOT / 'B4102_zones.png').read_bytes()).decode(),
        '__PLANNER_CORE__': (ROOT / 'planner_core.js').read_text(encoding='utf8'),
        '__EDITOR_CORE__': (ROOT / 'manual_editor_core.js').read_text(encoding='utf8'),
        '__MAP_DATA__': json.dumps(dict(width=width, height=height, pixels=pixels), separators=(',', ':')),
        '__CONFIG__': json.dumps(config, ensure_ascii=False).replace('</', '<\\/'),
    }
    for marker, value in replacements.items():
        template = template.replace(marker, value)
    (ROOT / 'B4102_map_editor.html').write_text(template, encoding='utf8')
    print(ROOT / 'B4102_map_editor.html')


if __name__ == '__main__':
    main()
