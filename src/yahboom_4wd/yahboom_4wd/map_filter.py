"""Conservative removal of isolated single-cell speckles in saved trinary maps."""

import json
import os
from pathlib import Path
import shutil

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml


def remove_speckles(pixels, metadata):
    if metadata.get('mode', 'trinary') != 'trinary' or metadata.get('negate', 0) != 0:
        raise ValueError('Map filter supports non-negated trinary maps only')
    probability = (255.0 - pixels.astype(np.float32)) / 255.0
    occupied = probability > float(metadata['occupied_thresh'])
    free = probability < float(metadata['free_thresh'])
    labels, count = ndimage.label(occupied, structure=np.ones((3, 3)))
    sizes = np.bincount(labels.ravel(), minlength=count + 1)
    # Only one-cell islands with a fully free two-cell ring qualify.
    # Preserve walls of any thickness, multi-cell objects and all unknown boundaries.
    islands = occupied & (sizes[labels] == 1)
    non_free_count = ndimage.convolve((~free).astype(np.int16), np.ones((5, 5), dtype=np.int16),
                                     mode='constant', cval=1)
    remove = islands & (non_free_count == 1)
    result = pixels.copy()
    result[remove] = 254
    return result, int(remove.sum())


def filter_saved_map(map_yaml):
    path = Path(map_yaml)
    metadata = yaml.safe_load(path.read_text())
    image_path = (path.parent / metadata['image']).resolve()
    if image_path.parent != path.parent.resolve():
        raise ValueError('Map image must be in the saved map directory')
    raw = path.parent / 'raw'
    raw.mkdir(exist_ok=True)
    raw_yaml = raw / path.name
    raw_image = raw / image_path.name
    # Repeat filtering always starts from the original image.
    if not raw_yaml.exists():
        shutil.copy2(path, raw_yaml)
        shutil.copy2(image_path, raw_image)
    with Image.open(raw_image) as image:
        if image.mode != 'L':
            raise ValueError('Expected an 8-bit grayscale map image')
        original = np.asarray(image).copy()
    filtered, changed = remove_speckles(original, metadata)
    temporary = image_path.with_suffix('.filter.tmp')
    try:
        Image.fromarray(filtered).save(temporary, format='PPM')
        os.replace(temporary, image_path)
    finally:
        temporary.unlink(missing_ok=True)
    report = {'removed_single_cells': changed, 'resolution': metadata['resolution'],
              'raw_map': str(Path('raw') / path.name)}
    (path.parent / 'filter_report.json').write_text(json.dumps(report, indent=2) + '\n')
    return changed


def main():
    import argparse

    parser = argparse.ArgumentParser(description='Lọc bản đồ đã lưu, giữ bản gốc trong raw/.')
    parser.add_argument('map_yaml', type=Path)
    args = parser.parse_args()
    try:
        removed = filter_saved_map(args.map_yaml.expanduser().resolve())
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(f'Không thể lọc bản đồ: {error}') from None
    print(f'Đã loại {removed} ô nhiễu đơn lẻ. Bản gốc nằm trong thư mục raw/.')
