"""ROS-independent map coordinates, obstacle clearance, and named destinations."""
import heapq
import hashlib
import json
import math
import re
import unicodedata
from pathlib import Path


def finite(value):
    if isinstance(value, bool):
        raise ValueError('boolean is not a coordinate')
    n = float(value)
    if not math.isfinite(n):
        raise ValueError('finite number required')
    return n


class MapModel:
    def __init__(self, config, config_dir):
        self.config = config
        meta = config['map']
        self.path = (Path(config_dir) / meta['image']).resolve()
        raw = self.path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != meta['sha256']:
            raise ValueError('地図画像のハッシュが設定と一致しません')
        parts = ' '.join(line.split('#')[0] for line in raw.decode('ascii').splitlines()).split()
        if parts[0] != 'P2' or int(parts[3]) != 255:
            raise ValueError('P2/255形式のPGMが必要です')
        self.width, self.height = map(int, parts[1:3])
        self.pixels = list(map(int, parts[4:]))
        if len(self.pixels) != self.width * self.height or any(not 0 <= p <= 255 for p in self.pixels):
            raise ValueError('地図の画素数または値が不正です')
        self.resolution = finite(meta['resolution'])
        self.origin = tuple(map(finite, meta['origin']))
        if self.resolution <= 0 or len(self.origin) != 3:
            raise ValueError('地図の原点・解像度が不正です')
        self.radius = finite(config['robot_radius_plus_margin'])
        if self.radius <= 0:
            raise ValueError('機体半径と余裕の合計は正数にしてください')
        lo, hi = finite(meta['free_thresh']), finite(meta['occupied_thresh'])
        if not 0 <= lo < hi <= 1:
            raise ValueError('地図のしきい値が不正です')
        self.occupancy = []
        for p in self.pixels:
            occ = p / 255 if meta.get('negate', 0) else 1 - p / 255
            self.occupancy.append(0 if occ < lo else 100 if occ > hi else -1)
        self.safe = self._safe_cells()

    def _safe_cells(self):
        # Conservative disk of blocked-cell offsets, including outside-map cells.
        limit = self.radius / self.resolution + math.sqrt(2)
        reach = math.ceil(limit)
        offsets = [(dx, dy) for dy in range(-reach, reach + 1) for dx in range(-reach, reach + 1) if math.hypot(dx, dy) <= limit + 1e-10]
        result = bytearray(self.width * self.height)
        for y in range(self.height):
            for x in range(self.width):
                i = y * self.width + x
                if self.occupancy[i] != 0:
                    continue
                result[i] = all(0 <= x + dx < self.width and 0 <= y + dy < self.height and self.occupancy[(y + dy) * self.width + x + dx] == 0 for dx, dy in offsets)
        return result

    def world(self, cell):
        x, y = cell
        lx, ly = (x + .5) * self.resolution, (self.height - y - .5) * self.resolution
        ox, oy, yaw = self.origin
        return (ox + math.cos(yaw) * lx - math.sin(yaw) * ly,
                oy + math.sin(yaw) * lx + math.cos(yaw) * ly)

    def cell(self, point):
        dx, dy = finite(point[0]) - self.origin[0], finite(point[1]) - self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        if not 0 <= lx < self.width * self.resolution or not 0 <= ly < self.height * self.resolution:
            raise ValueError('指定座標は地図の範囲外です')
        # Decimal mat coordinates can land on a cell edge (0.6 / 0.05 ~= 11.999999999).
        # Remove floating-point roundoff without moving physically distinct points.
        cx = min(self.width - 1, math.floor(lx / self.resolution + 1e-9))
        cy = min(self.height - 1, math.floor(ly / self.resolution + 1e-9))
        return (cx, self.height - 1 - cy)

    def traversable(self, cell):
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height and bool(self.safe[y * self.width + x])

    def plan(self, start_world, goal_world):
        start, goal = self.cell(start_world), self.cell(goal_world)
        if not self.traversable(start) or not self.traversable(goal):
            raise ValueError('始点または終点が走行可能領域にありません')
        q, costs, parents = [(0, 0, start)], {start: 0}, {}
        while q:
            _, cost, cell = heapq.heappop(q)
            if cost > costs[cell]:
                continue
            if cell == goal:
                path = [cell]
                while path[-1] != start:
                    path.append(parents[path[-1]])
                return [self.world(p) for p in reversed(path)]
            x, y = cell
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    nxt = (x + dx, y + dy)
                    if not (dx or dy) or not self.traversable(nxt):
                        continue
                    if dx and dy and not (self.traversable((x + dx, y)) and self.traversable((x, y + dy))):
                        continue
                    new_cost = cost + math.hypot(dx, dy)
                    if new_cost < costs.get(nxt, math.inf):
                        costs[nxt], parents[nxt] = new_cost, cell
                        heuristic = math.hypot(nxt[0] - goal[0], nxt[1] - goal[1])
                        heapq.heappush(q, (new_cost + heuristic, new_cost, nxt))
        raise ValueError('この2点を結ぶ走行可能な経路が見つかりません')


def normalize_destination(text):
    text = unicodedata.normalize('NFKC', str(text)).strip()
    # Limited boundary to the speech/intent component; no free-form guessing.
    match = re.fullmatch(r'(?:区画\s*)?([A-Za-z]+)[ -]?([0-9]+)(?:(?:へ|に)(?:移動して|行って|移動|行く)(?:ください)?)?[。.!！]?', text)
    return match.group(1).upper() + match.group(2).zfill(2) if match else text


class DestinationRegistry:
    def __init__(self, config_path):
        self.path = Path(config_path).resolve()
        self.config = json.loads(self.path.read_text(encoding='utf8'))
        self.map = MapModel(self.config, self.path.parent)
        self.destinations = self.config['destinations']
        self.lookup = {}
        for name, entry in self.destinations.items():
            for alias in [name] + entry.get('aliases', []):
                key = normalize_destination(alias)
                if key in self.lookup and self.lookup[key] != name:
                    raise ValueError('目的地の別名が重複しています: ' + key)
                self.lookup[key] = name

    def resolve(self, request):
        if isinstance(request, dict):
            if 'x' not in request or 'y' not in request or any(k not in ('x', 'y', 'yaw') for k in request):
                raise ValueError('座標指示にはx・y、任意でyawを指定してください')
            x, y, yaw = finite(request['x']), finite(request['y']), finite(request.get('yaw', 0))
            if not self.map.traversable(self.map.cell((x, y))):
                raise ValueError('指定座標は障害物・未知領域または余裕幅の内側です')
            return dict(id='coordinate', x=x, y=y, yaw=yaw)
        name = self.lookup.get(normalize_destination(request))
        if name is None:
            phrase = unicodedata.normalize('NFKC', str(request)).strip()
            match = re.fullmatch(r'(.+?)(?:へ|に)(?:移動して|行って|移動|行く)(?:ください)?[。.!！]?', phrase)
            if match:
                name = self.lookup.get(normalize_destination(match.group(1)))
        if name is None:
            raise ValueError('未登録の目的地です: ' + str(request))
        entry = self.destinations[name]
        x, y, yaw = finite(entry['x']), finite(entry['y']), finite(entry.get('yaw', 0))
        if not self.map.traversable(self.map.cell((x, y))):
            raise ValueError('目的地の座標が走行可能領域にありません: ' + name)
        return dict(id=name, x=x, y=y, yaw=yaw)


def parse_request(text):
    if len(text) > 1000:
        raise ValueError('指示が長すぎます')
    if text.strip().startswith('{'):
        data = json.loads(text)
        if 'x' in data or 'y' in data:
            return {key: data[key] for key in ('x', 'y', 'yaw') if key in data}, str(data.get('request_id', ''))[:100]
        if not isinstance(data.get('destination'), (str, dict)):
            raise ValueError('destinationは登録名またはx/y座標にしてください')
        return data['destination'], str(data.get('request_id', ''))[:100]
    return text, ''
