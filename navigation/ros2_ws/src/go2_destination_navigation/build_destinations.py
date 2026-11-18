"""Build 1m destination cells and a static-image-first map selector. No ROS required."""
from pathlib import Path
import argparse
import base64
from collections import defaultdict
import hashlib
import html
import json
import math
import shutil

from map_model import MapModel
from grid_geometry import grid_to_world, world_to_grid, rotate_grid

ROOT = Path(__file__).resolve().parent
DISPLAY_CLOCKWISE_DEGREES = 12.0


def column_label(number):
    result = ''
    while number >= 0:
        result = chr(65 + number % 26) + result
        number = number // 26 - 1
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rotate-grid-ccw', type=float, help='区画のみを地図座標で反時計回りに追加回転し、目的地を再計算')
    args = parser.parse_args()
    from PIL import Image, ImageDraw, ImageFont
    (ROOT / 'maps').mkdir(exist_ok=True)
    (ROOT / 'config').mkdir(exist_ok=True)
    for name in ('map.pgm', 'map.yaml'):
        original = ROOT.parent / 'maps' / 'B4102' / name
        if original.exists():
            shutil.copy2(original, ROOT / 'maps' / name)
        elif not (ROOT / 'maps' / name).exists():
            raise FileNotFoundError('同梱地図が見つかりません: ' + name)
    path = ROOT / 'config' / 'destinations.json'
    if path.exists():
        config = json.loads(path.read_text(encoding='utf8'))
    else:
        config = dict(schema='go2-destinations-v1', frame_id='map', base_frame='base_link', map_coordinates_verified=False,
                      robot_radius_plus_margin=.35, navigation_timeout=180,
                      map=dict(image='../maps/map.pgm', sha256=hashlib.sha256((ROOT / 'maps' / 'map.pgm').read_bytes()).hexdigest(),
                               resolution=.1, origin=[-7.1, -8.2, 0.0], negate=0, free_thresh=.196, occupied_thresh=.65), destinations={})
    model = MapModel(config, ROOT / 'config')
    display_clockwise_degrees = float(config.get('display', {}).get('clockwise_degrees', DISPLAY_CLOCKWISE_DEGREES))
    safe = [i for i, ok in enumerate(model.safe) if ok]
    if not safe:
        raise ValueError('走行可能な区画がありません')
    world_points = [model.world((i % model.width, i // model.width)) for i in safe]
    ox, oy = math.floor(min(p[0] for p in world_points)), math.floor(min(p[1] for p in world_points))
    if args.rotate_grid_ccw is not None:
        if not math.isfinite(args.rotate_grid_ccw):
            parser.error('回転角は有限の数値にしてください')
        if any(entry.get('aliases') for entry in config['destinations'].values()):
            parser.error('名前付き目的地があります。既存の名前と実座標の対応を確認してから区画を変更してください')
        grid = config.get('grid', dict(origin=[ox, oy], cell_size_m=1.0))
        if 'rotation_pivot_world' in grid:
            pivot = grid['rotation_pivot_world']
        else:
            bounds = [entry['grid_bounds'] for entry in config['destinations'].values()]
            pivot = [(min(b[0] for b in bounds) + max(b[2] for b in bounds)) / 2,
                     (min(b[1] for b in bounds) + max(b[3] for b in bounds)) / 2]
        updated_grid = rotate_grid(grid, -args.rotate_grid_ccw, pivot)
        size = updated_grid['cell_size_m']
        local = [world_to_grid(point, updated_grid) for point in world_points]
        min_column = math.floor(min(p[0] for p in local) / size)
        min_row = math.floor(min(p[1] for p in local) / size)
        updated_grid['origin'] = list(grid_to_world((min_column * size, min_row * size), updated_grid))
        backup = path.with_name('destinations_before_grid_rotation.json')
        if not backup.exists():
            shutil.copy2(path, backup)
        config['grid'] = updated_grid
        config['destinations'] = {}
        config['map_coordinates_verified'] = False
    # Rebuilding preserves user-selected coordinates/aliases; grid IDs are stable for this config.
    if not config['destinations']:
        grid = config.setdefault('grid', dict(origin=[ox, oy], cell_size_m=1.0, row_direction='+y', column_direction='+x'))
        size = grid['cell_size_m']
        groups = defaultdict(list)
        for i, point in zip(safe, world_points):
            local = world_to_grid(point, grid)
            column, row = math.floor(local[0] / size), math.floor(local[1] / size)
            groups[(column, row)].append((point, i))
        for (column, row), options in sorted(groups.items()):
            center = grid_to_world(((column + .5) * size, (row + .5) * size), grid)
            point, _ = min(options, key=lambda p: math.dist(p[0], center))
            name = column_label(column) + str(row + 1).zfill(2)
            bounds = [column * size, row * size, (column + 1) * size, (row + 1) * size]
            polygon = [list(grid_to_world(p, grid)) for p in [(bounds[0], bounds[1]), (bounds[2], bounds[1]), (bounds[2], bounds[3]), (bounds[0], bounds[3])]]
            config['destinations'][name] = dict(x=round(point[0], 6), y=round(point[1], 6), yaw=0.0, aliases=[],
                                               grid_bounds_local=bounds, grid_polygon_world=polygon)
        path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding='utf8')
    # Static map is present in the original document, even if scripts never run.
    scale = 8
    image = Image.frombytes('L', (model.width, model.height), bytes(model.pixels)).convert('RGB').resize((model.width * scale, model.height * scale), Image.Resampling.NEAREST)
    try:
        font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 17)
    except OSError:
        font = ImageFont.load_default()
    xs = [i % model.width for i in safe]
    ys = [i // model.width for i in safe]
    crop = (max(0, min(xs) - 12), max(0, min(ys) - 12), min(model.width, max(xs) + 13), min(model.height, max(ys) + 13))
    image = image.crop(tuple(v * scale for v in crop))
    original_width, original_height = image.size
    image = image.rotate(-display_clockwise_degrees, resample=Image.Resampling.NEAREST,
                         expand=True, fillcolor=(127, 127, 127))
    draw = ImageDraw.Draw(image)
    angle = math.radians(display_clockwise_degrees)

    def display_point(px, py):
        # Same visual transform for map, grid boundaries, labels and click targets.
        # World coordinates and the navigation map are deliberately not transformed.
        dx = px - crop[0] * scale - original_width / 2
        dy = py - crop[1] * scale - original_height / 2
        return (math.cos(angle) * dx - math.sin(angle) * dy + image.width / 2,
                math.sin(angle) * dx + math.cos(angle) * dy + image.height / 2)

    points = []
    label_rectangles = []
    for name, entry in config['destinations'].items():
        cell = model.cell((entry['x'], entry['y']))
        px, py = (cell[0] + .5) * scale, (cell[1] + .5) * scale
        # Region bounds are converted through the map origin (yaw may be nonzero).
        if 'grid_polygon_world' in entry:
            world_corners = entry['grid_polygon_world']
        elif 'grid_bounds' in entry:
            bounds = entry['grid_bounds']
            world_corners = [(bounds[0], bounds[1]), (bounds[2], bounds[1]), (bounds[2], bounds[3]), (bounds[0], bounds[3])]
        else:
            world_corners = []
        corners = []
        c, s = math.cos(model.origin[2]), math.sin(model.origin[2])
        for wx, wy in world_corners:
            dx, dy = wx - model.origin[0], wy - model.origin[1]
            corners.append(((c * dx + s * dy) / model.resolution * scale, (model.height - (-s * dx + c * dy) / model.resolution) * scale))
        corners = [display_point(*point) for point in corners]
        if corners:
            draw.line(corners + [corners[0]], fill=(80, 130, 170), width=1)
        px, py = display_point(px, py)
        tw = draw.textbbox((0, 0), name, font=font)[2]
        target_x, target_y = px, py
        for dx, dy in [(0, 0), (0, -27), (0, 27), (-38, 0), (38, 0), (-38, -27), (38, 27), (0, -54), (0, 54)]:
            tx, ty = target_x + dx, target_y + dy
            rectangle = (tx - tw / 2 - 3, ty - 12, tx + tw / 2 + 3, ty + 12)
            if rectangle[0] < 0 or rectangle[1] < 0 or rectangle[2] >= image.width or rectangle[3] >= image.height:
                continue
            if all(rectangle[2] + 3 < r[0] or rectangle[0] - 3 > r[2] or rectangle[3] + 3 < r[1] or rectangle[1] - 3 > r[3] for r in label_rectangles):
                px, py = tx, ty
                break
        label_rectangles.append((px - tw / 2 - 3, py - 12, px + tw / 2 + 3, py + 12))
        if (px, py) != (target_x, target_y):
            draw.line([(target_x, target_y), (px, py)], fill=(30, 80, 150), width=1)
            draw.ellipse((target_x - 2, target_y - 2, target_x + 2, target_y + 2), fill=(30, 80, 150))
        draw.rectangle((px - tw / 2 - 3, py - 12, px + tw / 2 + 3, py + 12), fill=(245, 250, 255), outline=(30, 80, 150))
        draw.text((px - tw / 2, py - 10), name, fill=(10, 40, 90), font=font)
        points.append(dict(id=name, x=px / image.width * 100, y=py / image.height * 100))
    # Replace after writing: browsers/viewers may still hold the previous image open.
    temporary_image = ROOT / 'B4102_zones.new.png'
    image.save(temporary_image)
    temporary_image.replace(ROOT / 'B4102_zones.png')
    png_data = base64.b64encode((ROOT / 'B4102_zones.png').read_bytes()).decode()
    template = (ROOT / 'destination_map.template.html').read_text(encoding='utf8')
    buttons = ''.join('<button class="zone" data-zone="{id}" aria-label="区画{id}を選択" style="left:{x:.4f}%;top:{y:.4f}%">{id}</button>'.format(**p) for p in points)
    grid_degrees = math.degrees(config.get('grid', {}).get('yaw_rad', 0))
    output = template.replace('__CELL_SIZE__', f"{config['grid']['cell_size_m']:g}").replace('__DISPLAY_DEGREES__', f'{display_clockwise_degrees:g}').replace('__GRID_DEGREES__', f'{grid_degrees:g}').replace('__MAP_PNG__', 'data:image/png;base64,' + png_data).replace('__ZONE_BUTTONS__', buttons).replace('__CONFIG__', json.dumps(config, ensure_ascii=False).replace('</', '<\\/'))
    (ROOT / 'B4102_destination_map.html').write_text(output, encoding='utf8')
    with (ROOT / 'destinations.csv').open('w', encoding='utf8') as stream:
        stream.write('destination,x_m,y_m,yaw_rad\n')
        for name, entry in config['destinations'].items():
            stream.write(f"{name},{entry['x']},{entry['y']},{entry['yaw']}\n")
    print(json.dumps(dict(destinations=len(config['destinations']), grid_origin=[ox, oy], output=str(ROOT / 'B4102_destination_map.html')), ensure_ascii=False))


if __name__ == '__main__':
    main()
