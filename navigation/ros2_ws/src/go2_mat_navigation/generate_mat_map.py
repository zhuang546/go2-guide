"""Regenerate mat map/coordinates from mat_map/layout.json. Requires Pillow; no ROS or robot commands."""
import csv
import hashlib
import math
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from map_model import MapModel

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'mat_map'
LAYOUT = json.loads((OUTPUT / 'layout.json').read_text(encoding='utf8'))
COLS, ROWS, MAT_SIZE = LAYOUT['columns'], LAYOUT['rows'], LAYOUT['mat_size_m']
RESOLUTION = LAYOUT['resolution_m']
if (isinstance(COLS, bool) or isinstance(ROWS, bool) or not isinstance(COLS, int) or not isinstance(ROWS, int)
        or (COLS, ROWS) != (14, 27) or not math.isfinite(MAT_SIZE) or MAT_SIZE <= 0
        or not math.isfinite(RESOLUTION) or RESOLUTION <= 0):
    raise ValueError('layout.jsonの寸法・解像度が不正です')
WIDTH_M, HEIGHT_M = COLS * MAT_SIZE, ROWS * MAT_SIZE
PIXELS = (WIDTH_M / RESOLUTION, HEIGHT_M / RESOLUTION)
if not all(math.isclose(p, round(p), abs_tol=1e-8) for p in PIXELS):
    raise ValueError('地図寸法は解像度の整数倍にしてください')


def font(size):
    for name in ('C:/Windows/Fonts/YuGothM.ttc', 'C:/Windows/Fonts/meiryo.ttc',
                 '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main():
    OUTPUT.mkdir(exist_ok=True)
    cells = []
    for row in range(1, ROWS + 1):
        for column in range(1, COLS + 1):
            cells.append(dict(id=f'{chr(64 + column)}{row:02d}', column=column, row=row,
                              x_m=round((column - .5) * MAT_SIZE, 2),
                              y_m=round((row - .5) * MAT_SIZE, 2)))
    metadata = dict(schema='go2-mat-coordinate-reference-v1', width_m=WIDTH_M, height_m=HEIGHT_M,
                    columns=COLS, rows=ROWS, mat_size_m=MAT_SIZE,
                    origin='図の左下のマット外周角', x_direction='図の右', y_direction='図の上',
                    cell_coordinate='マット中心', obstacles_predefined=False,
                    robot_alignment_verified=False, navigation_enabled=False, mats=cells)
    with (OUTPUT / 'mat_coordinates.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=['id', 'column', 'row', 'x_m', 'y_m'], lineterminator='\n')
        writer.writeheader()
        writer.writerows(cells)

    step, left, top = 60, 100, 140
    width, height = COLS * step, ROWS * step
    image = Image.new('RGB', (1080, 1900), '#f3f6fa')
    draw = ImageDraw.Draw(image)
    ink, blue = '#17324e', '#2165ac'
    draw.text((left, 22), '教室マット座標マップ', font=font(32), fill=ink)
    draw.text((left, 72), f'横{COLS}枚 × 縦{ROWS}枚｜1枚 {MAT_SIZE:g} m四方｜全体 {WIDTH_M:.1f} m × {HEIGHT_M:.1f} m', font=font(19), fill=ink)
    draw.text((left - 43, top - 33), '行', font=font(16), fill=ink)
    draw.text((left + width + 22, top - 33), 'Y [m]', font=font(16), fill=ink)
    groups = []
    for cell in cells:
        c, r = cell['column'] - 1, cell['row'] - 1
        x, y = left + c * step, top + (ROWS - 1 - r) * step
        fill = '#ffffff' if (c + r) % 2 == 0 else '#eaf1fa'
        draw.rectangle((x, y, x + step, y + step), fill=fill)
        draw.text((x + step / 2, y + step / 2), cell['id'], anchor='mm', font=font(16), fill=ink)
        # SVG coordinates use the top-left for drawing; map coordinates use the bottom-left.
        groups.append(f'<g tabindex="0" role="button" aria-label="{cell["id"]} X {cell["x_m"]} Y {cell["y_m"]}" '
                      f'data-id="{cell["id"]}"><rect x="{c*step}" y="{(ROWS-1-r)*step}" width="60" height="60" fill="{fill}"/>'
                      f'<text x="{c*step+30}" y="{(ROWS-1-r)*step+30}">{cell["id"]}</text></g>')
    for c in range(COLS + 1):
        x = left + c * step
        draw.line((x, top, x, top + height), fill='#9aafc5', width=1)
    for r in range(ROWS + 1):
        y = top + r * step
        draw.line((left, y, left + width, y), fill='#9aafc5', width=1)
    draw.rectangle((left, top, left + width, top + height), outline=blue, width=3)
    for c in range(COLS):
        x = left + (c + .5) * step
        draw.text((x, top - 22), chr(65 + c), anchor='mm', font=font(20), fill=blue)
        draw.text((x, top + height + 23), f'{(c+.5)*MAT_SIZE:.2f}', anchor='mm', font=font(17), fill=ink)
    for r in range(ROWS):
        y = top + (ROWS - r - .5) * step
        draw.text((left - 24, y), f'{r+1:02d}', anchor='mm', font=font(18), fill=blue)
        draw.text((left + width + 40, y), f'{(r+.5)*MAT_SIZE:.2f}', anchor='mm', font=font(17), fill=ink)
    draw.ellipse((left-5, top+height-5, left+5, top+height+5), fill='#d34b2e')
    draw.text((left, top + height + 51), '原点 (0, 0)  → X [m]　／　各マットの中心を代表座標とします', font=font(18), fill=ink)
    draw.text((left, top + height + 86), '障害物は未設定。図の向きと実際の教室・GO2の向きは、走行前に対応付けます。', font=font(17), fill=ink)
    image.save(OUTPUT / 'classroom_mat_map.png')

    page = '''<!doctype html><html lang="ja"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>教室マット座標マップ</title><style>*{box-sizing:border-box}body{margin:0;background:#f3f6fa;color:#17324e;font:16px/1.7 system-ui,sans-serif}main{max-width:1160px;margin:auto;padding:24px}h1{margin:0;font-size:27px}.layout{display:grid;grid-template-columns:minmax(0,1fr) 270px;gap:24px}.map{background:white;padding:8px;border:1px solid #b0c0d0}svg{display:block;width:100%;height:auto}g{cursor:pointer}rect{stroke:#9aafc5;stroke-width:1}text{text-anchor:middle;dominant-baseline:central;font:17px system-ui;pointer-events:none;fill:#17324e}g:focus{outline:none}g:focus rect,g.selected rect{fill:#ffdf87;stroke:#b46d00;stroke-width:3}aside{position:sticky;top:18px;align-self:start;background:white;padding:18px;border-radius:8px}label{display:block}input{padding:9px;width:100%;font:inherit}button{padding:9px 14px;margin-top:10px;font:inherit;background:#2165ac;color:white;border:0;border-radius:5px;cursor:pointer}#result{margin-top:18px;font-size:20px}.note{font-size:14px;color:#526579}a{color:#2165ac}@media(max-width:750px){.layout{grid-template-columns:1fr}aside{position:static;grid-row:1}main{padding:14px}}</style>
<main><h1>教室マット座標マップ</h1><p>__SUMMARY__</p>
<p>左下が原点 (0, 0)。右が＋X、上が＋Y。列は左からA〜N、行は下から01〜27です。</p>
<div class="layout"><div class="map"><svg viewBox="0 0 840 1620" aria-label="教室の378枚のマット">__CELLS__</svg><p class="note">左下：A01／右上：N27　　格子線はマットの境界で、障害物ではありません。</p></div>
<aside><label for="mat">マット番号（例：G14）</label><input id="mat" value="G14"><button id="find">座標を確認</button><div id="result" role="status"></div>
<p class="note">地図をクリックしても選べます。表示する座標は各マットの中心です。</p><p class="note">座標確認用です。この画面からGO2へ移動指令は送りません。壁際などは機体の大きさを考慮して移動可否を判断する必要があります。</p>
<a href="classroom_mat_map.png">画像を開く</a><br><a href="mat_coordinates.csv" download>座標一覧CSV</a></aside></div></main>
<script>const mats=__DATA__;function select(id){id=id.normalize('NFKC').trim().toUpperCase();const m=mats.find(m=>m.id===id);document.querySelectorAll('g.selected').forEach(g=>g.classList.remove('selected'));if(!m){document.getElementById('result').textContent='A01〜N27の番号を入力してください。';return}document.querySelector('[data-id="'+m.id+'"]').classList.add('selected');document.getElementById('mat').value=m.id;document.getElementById('result').textContent=m.id+'：X = '+m.x_m.toFixed(2)+' m ／ Y = '+m.y_m.toFixed(2)+' m';}document.querySelectorAll('g').forEach(g=>{g.onclick=()=>select(g.dataset.id);g.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();select(g.dataset.id)}}});document.getElementById('find').onclick=()=>select(document.getElementById('mat').value);document.getElementById('mat').onkeydown=e=>{if(e.key==='Enter')select(e.target.value)};select('G14');</script></html>'''
    page = page.replace('__CELLS__', ''.join(groups)).replace('__DATA__', json.dumps(cells))
    page = page.replace('__SUMMARY__', f'横{COLS}枚 × 縦{ROWS}枚｜1枚{MAT_SIZE*100:g} cm四方｜横{WIDTH_M:.1f} m × 縦{HEIGHT_M:.1f} m')
    (OUTPUT / 'classroom_mat_map.html').write_text(page, encoding='utf8', newline='\n')
    write_navigation(cells)
    print(OUTPUT)


def write_navigation(cells):
    target = OUTPUT / 'config' / 'destinations.json'
    config = json.loads(target.read_text(encoding='utf8'))
    w, h = map(round, PIXELS)
    pixels = [0 if x in (0, w-1) or y in (0, h-1) else 254 for y in range(h) for x in range(w)]
    raw = (f'P2\n{w} {h}\n255\n' + '\n'.join(' '.join(map(str, pixels[y*w:(y+1)*w])) for y in range(h)) + '\n').encode('ascii')
    (OUTPUT / 'navigation_map.pgm').write_bytes(raw)
    config['map'].update(sha256=hashlib.sha256(raw).hexdigest(), resolution=RESOLUTION)
    config['grid']['cell_size_m'] = MAT_SIZE
    config['map_coordinates_verified'] = False
    previous = config['destinations']
    config['destinations'], config['rejected_mats'] = {}, []
    model = MapModel(config, target.parent)
    for mat in cells:
        if model.traversable(model.cell((mat['x_m'], mat['y_m']))):
            entry = dict(previous.get(mat['id'], {}))
            entry.update(x=mat['x_m'], y=mat['y_m'])
            entry.setdefault('yaw', 0.)
            entry.setdefault('aliases', [])
            config['destinations'][mat['id']] = entry
        else:
            config['rejected_mats'].append(mat['id'])
    target.write_text(json.dumps(config, ensure_ascii=False, indent=2) + '\n', encoding='utf8', newline='\n')
    (OUTPUT / 'navigation_map.yaml').write_text(f'image: navigation_map.pgm\nmode: trinary\nresolution: {RESOLUTION:g}\n'
        'origin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='ascii')


if __name__ == '__main__':
    main()
