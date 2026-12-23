"""Validate/import editor exports, and choose the driving engine."""
import json
import os
from pathlib import Path
import shutil
import tempfile

from map_model import DestinationRegistry, MapModel


def nav_engine():
    """走行エンジン。local（既定）＝go2_local_nav.py、nav2＝以前のNav2。環境変数GO2_NAV_ENGINEで切り替える。"""
    engine = os.environ.get('GO2_NAV_ENGINE') or 'local'
    if engine not in ('local', 'nav2'):
        raise ValueError('GO2_NAV_ENGINEはlocalかnav2にしてください: ' + engine)
    return engine


def import_editor_config(source, target):
    source, target = Path(source).resolve(), Path(target).resolve()
    config = json.loads(source.read_text(encoding='utf-8-sig'))
    # Browser exports keep a package-relative image path, even in Downloads.
    image = (target.parent / '../maps/map.pgm').resolve()
    config['map']['image'] = str(image)
    model = MapModel(config, target.parent)  # checks source PGM hash and metadata
    for key, entry in config['destinations'].items():
        if not model.traversable(model.cell((entry['x'], entry['y']))):
            raise ValueError('目的地が走行可能領域にありません: ' + key)
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', suffix='.json', dir=target.parent, delete=False, encoding='utf8') as stream:
            # Relative path keeps the whole folder portable between Windows/Ubuntu.
            config['map']['image'] = '../maps/map.pgm'
            json.dump(config, stream, ensure_ascii=False, indent=2)
            temp = Path(stream.name)
        registry = DestinationRegistry(temp)
        for name in registry.destinations:
            registry.resolve(name)
        if target.exists():
            shutil.copy2(target, target.with_name('destinations_before_import.json'))
        temp.replace(target)
        temp = None
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
    return target
