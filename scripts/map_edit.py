#!/usr/bin/env python3
"""校验并暂存用户选定的二维地图；不修改原件，不连接 ROS 或远端。"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys

import yaml

from map_validation import map_identity, validate_map_content, validate_map_pair


def prepare(source, world, output=None):
    source = Path(source).expanduser().absolute()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', world):
        raise ValueError('地图名只能包含字母、数字、下划线和短横线')
    identity = validate_map_content(source)
    config, image, yaml_data = map_identity(source)
    image_data = image.read_bytes()
    if (hashlib.sha256(yaml_data).hexdigest() != identity['yaml_sha256'] or
            hashlib.sha256(image_data).hexdigest() != identity['image_sha256']):
        raise ValueError('地图在读取期间发生变化，请完成编辑并保存后重试')

    # pull-slam 留下原始副本。编辑像素不能暗中改变地图的坐标或大小。
    original_dir = source.parent/'.original'
    compared = False
    if original_dir.exists():
        original = original_dir/source.name
        previous = validate_map_content(original)
        old_config, _, _ = map_identity(original)
        if (identity['width'], identity['height']) != (previous['width'], previous['height']):
            raise ValueError('编辑后图像尺寸改变；请撤销裁剪/缩放，保持原图像素尺寸')
        for key in ('resolution', 'origin', 'negate', 'free_thresh', 'occupied_thresh', 'mode'):
            default = 'trinary' if key == 'mode' else None
            if config.get(key, default) != old_config.get(key, default):
                raise ValueError('编辑后地图 '+key+' 改变；请保留原始 YAML 的坐标与阈值')
        compared = True

    if output is not None:
        output = Path(output)
        target_yaml = output/(world+'.yaml')
        target_image = output/(world+'.pgm')
        config['image'] = target_image.name
        with target_image.open('xb') as stream:
            stream.write(image_data)
        with target_yaml.open('x') as stream:
            stream.write(yaml.safe_dump(config, allow_unicode=True, sort_keys=False))
        validate_map_pair(target_yaml, target_image.name)

    return {'source_yaml': str(source), 'source_image': str(image), 'world': world,
            'width': identity['width'], 'height': identity['height'],
            'image_sha256': identity['image_sha256'], 'compared_with_original': compared}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--world', required=True)
    parser.add_argument('--output', type=Path, help='已创建的空暂存目录；省略则只读校验')
    args = parser.parse_args()
    try:
        print(json.dumps(prepare(args.source, args.world, args.output), ensure_ascii=False, indent=2))
    except (OSError, ValueError, TypeError) as error:
        print('编辑地图校验失败：'+str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
