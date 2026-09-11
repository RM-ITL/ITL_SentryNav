#!/usr/bin/env python3
"""共用地图校验：部署文件身份、完整 YAML 元数据与 P2/P5 像素。"""

import argparse
import hashlib
import math
from pathlib import Path
import sys

import yaml


class _UniqueKeySafeLoader(yaml.SafeLoader):
    """拒绝重复字段，避免 PyYAML 与 yaml-cpp 分别选末值和首值。"""

    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            try:
                if key in result:
                    raise ValueError('YAML 字段重复：'+str(key))
                result[key] = self.construct_object(value_node, deep=deep)
            except TypeError as error:
                raise ValueError('YAML 字段名称不能是集合类型') from error
        return result


def load_yaml_document(source):
    """地图和 bag 共用无重复字段的安全 YAML 读取，保持 Python/C++ 解释一致。"""
    return yaml.load(source, Loader=_UniqueKeySafeLoader)


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name + ' 必须是有限数')
    return float(value)


def validate_pgm(data):
    """按完整像素数验证 PGM；不把二进制像素中的空白和井号当作头部。"""
    pos = 0
    whitespace = b' \t\r\n\v\f'

    def token(optional=False):
        nonlocal pos
        while pos < len(data):
            if data[pos] in whitespace:
                pos += 1
            elif data[pos] == 35:
                end = data.find(b'\n', pos)
                pos = len(data) if end < 0 else end + 1
            else:
                break
        if pos == len(data):
            if optional:
                return None
            raise ValueError('PGM 头部或像素内容不完整')
        start = pos
        while pos < len(data) and data[pos] not in whitespace and data[pos] != 35:
            pos += 1
        return data[start:pos]

    magic = token()
    if magic not in (b'P2', b'P5'):
        raise ValueError('地图图像必须是有效 P2/P5 PGM')
    width, height, maximum = int(token()), int(token()), int(token())
    if width <= 0 or height <= 0 or not 1 <= maximum <= 65535:
        raise ValueError('PGM 尺寸或灰度范围无效')
    count = width * height
    if magic == b'P5':
        if pos >= len(data) or data[pos] not in whitespace:
            raise ValueError('PGM 二进制头缺少分隔符')
        pos += 2 if data[pos:pos+2] == b'\r\n' else 1
        pixels = memoryview(data)[pos:]
        size = 1 if maximum < 256 else 2
        if len(pixels) != count * size:
            raise ValueError('PGM 像素字节数与尺寸不匹配')
        if size == 1 and maximum < 255 and max(pixels) > maximum:
            raise ValueError('PGM 像素超出灰度范围')
        if size == 2 and maximum < 65535:
            if any(int.from_bytes(pixels[i:i+2], 'big') > maximum for i in range(0, len(pixels), 2)):
                raise ValueError('PGM 像素超出灰度范围')
    else:
        if count > len(data):
            raise ValueError('PGM 像素内容不足')
        for _ in range(count):
            value = int(token())
            if not 0 <= value <= maximum:
                raise ValueError('PGM 像素超出灰度范围')
        if token(optional=True) is not None:
            raise ValueError('PGM 包含多余像素')
    return width, height


def checked_file(path, source_directory=None):
    """部署要求普通文件；安装链接只可指向本仓源码目录下的同名文件。"""
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError('地图文件不存在、为空或不是普通文件：'+str(path))
    resolved = path.resolve(strict=True)
    if source_directory is None:
        if path.is_symlink():
            raise ValueError('地图 YAML/图像必须是非符号链接普通文件：'+str(path))
    elif resolved not in (path.absolute(), Path(source_directory).absolute()/path.name):
        raise ValueError('安装地图越界或链接未指向本仓同名源码地图：'+str(path))
    return resolved


def map_identity(yaml_path, expected_image=None, source_directory=None):
    yaml_path = Path(yaml_path)
    checked_file(yaml_path, source_directory)
    yaml_data = yaml_path.read_bytes()
    try:
        config = load_yaml_document(yaml_data.decode('utf-8'))
    except (UnicodeError, yaml.YAMLError) as error:
        raise ValueError('地图 YAML 无法读取或解析：'+str(error)) from error
    if not isinstance(config, dict):
        raise ValueError('地图 YAML 必须是字段映射')
    image = config.get('image')
    if not isinstance(image, str) or not image or image != image.strip():
        raise ValueError('image 必须是非空字符串，不能有首尾空白')
    image_path = Path(image)
    if not image_path.is_absolute():
        image_path = yaml_path.parent/image_path
    resolved_image = checked_file(image_path, source_directory)
    if expected_image is not None:
        if Path(expected_image).name != expected_image or not expected_image.endswith('.pgm'):
            raise ValueError('预期图像必须是当前目录内的 PGM 文件名')
        expected_path = yaml_path.parent/expected_image
        if resolved_image != checked_file(expected_path, source_directory):
            raise ValueError('地图 YAML 的 image 未指向部署的 PGM：'+image+' != '+expected_image)
    return config, image_path, yaml_data


def validate_map_content(yaml_path, expected_image=None, *, source_directory=None):
    """返回实际校验的文件身份；相对 image 依据将传给 map_server 的 YAML 路径解析。"""
    yaml_path = Path(yaml_path)
    config, image_path, yaml_data = map_identity(yaml_path, expected_image, source_directory)
    try:
        if number(config['resolution'], 'resolution') <= 0:
            raise ValueError('resolution 必须大于零')
        origin = config['origin']
        if not isinstance(origin, list) or len(origin) != 3:
            raise ValueError('origin 必须包含三个有限数')
        for value in origin:
            number(value, 'origin')
        free = number(config['free_thresh'], 'free_thresh')
        occupied = number(config['occupied_thresh'], 'occupied_thresh')
        if not 0 <= free < occupied <= 1:
            raise ValueError('阈值必须满足 0 <= free_thresh < occupied_thresh <= 1')
        if type(config['negate']) is not int or config['negate'] not in (0, 1):
            raise ValueError('negate 必须是整数 0 或 1')
        if config.get('mode', 'trinary') not in ('trinary', 'scale', 'raw'):
            raise ValueError('未知地图 mode')
    except KeyError as error:
        raise ValueError('地图 YAML 缺少必要字段：'+str(error)) from error
    image_data = image_path.read_bytes()
    width, height = validate_pgm(image_data)
    return {'yaml_path': str(yaml_path.absolute()), 'image_path': str(image_path.absolute()),
            'yaml_resolved': str(yaml_path.resolve()), 'image_resolved': str(image_path.resolve()),
            'yaml_sha256': hashlib.sha256(yaml_data).hexdigest(),
            'image_sha256': hashlib.sha256(image_data).hexdigest(),
            'width': width, 'height': height}


def validate_map_pair(yaml_path, expected_image, *, source_directory=None):
    return validate_map_content(yaml_path, expected_image, source_directory=source_directory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('yaml_path', type=Path)
    parser.add_argument('--expected-image', help='要求 YAML 引用当前目录中的这个 PGM')
    parser.add_argument('--identity-only', action='store_true', help='只供分步部署校验文件配对')
    args = parser.parse_args()
    try:
        if args.identity_only:
            map_identity(args.yaml_path, args.expected_image)
        else:
            validate_map_content(args.yaml_path, args.expected_image)
        return 0
    except (OSError, ValueError, TypeError) as error:
        print('地图校验失败：'+str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
