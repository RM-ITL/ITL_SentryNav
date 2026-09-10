#!/usr/bin/env python3
"""从版本内模板生成持久 Fast DDS 显式 peer 配置，或核验已有配置。"""

import argparse
import hashlib
import ipaddress
import os
from pathlib import Path
import xml.etree.ElementTree as ET

NAMESPACE = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'
TEMPLATE = Path(__file__).resolve().parents[1]/'src/sentry_bringup/config/fastdds_unicast.xml'
ET.register_namespace('', NAMESPACE)


def generate(peer, domain, participants=120, output=None):
    address = ipaddress.IPv4Address(peer)
    if address.is_multicast or address.is_unspecified or str(address) == '255.255.255.255':
        raise ValueError('peer 必须是明确的 IPv4 单播地址')
    if not 0 <= domain <= 232 or not 1 <= participants <= 120:
        raise ValueError('domain 必须在 0–232，participant 数必须在 1–120')
    ports = [7400+250*domain+10+2*index for index in range(participants)]
    if max(ports) > 65535:
        raise ValueError('当前 domain 与 participant 数会超过 UDP 端口范围')
    tree = ET.parse(TEMPLATE)
    peers = tree.find('.//{'+NAMESPACE+'}initialPeersList')
    if peers is None:
        raise ValueError('Fast DDS 模板缺少 initialPeersList')
    for port in ports:
        locator = ET.SubElement(peers, '{'+NAMESPACE+'}locator')
        udp = ET.SubElement(locator, '{'+NAMESPACE+'}udpv4')
        ET.SubElement(udp, '{'+NAMESPACE+'}address').text = str(address)
        ET.SubElement(udp, '{'+NAMESPACE+'}port').text = str(port)
    if output is None:
        state = Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state')))
        output = state/'itl_sentry_nav/dds'/f'domain_{domain}_peer_{address}.xml'
    output = Path(output).expanduser().absolute()
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix('.xml.tmp')
    ET.indent(tree, space='  ')
    tree.write(temporary, encoding='UTF-8', xml_declaration=True)
    temporary.replace(output)
    return output


def describe(path):
    path = Path(path).expanduser().resolve(strict=True)
    content = path.read_bytes()
    tree = ET.fromstring(content)
    if tree.tag.split('}')[-1] not in ('dds', 'profiles'):
        raise ValueError('不是 Fast DDS profiles 根节点')
    peers = sorted({node.text for node in tree.findall(
        './/{'+NAMESPACE+'}initialPeersList//{'+NAMESPACE+'}address') if node.text})
    return (f'Fast DDS 配置：{path}\nSHA256：{hashlib.sha256(content).hexdigest()}\n'
            'peer：'+('、'.join(peers) if peers else '未声明显式 peer'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--peer', help='明确需要单播发现时填写 NUC IPv4')
    action.add_argument('--describe', type=Path, help='检查已有配置并打印路径、哈希和 peer')
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--participants', type=int, default=120)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        if args.describe:
            print(describe(args.describe))
        else:
            print(generate(args.peer, args.domain, args.participants, args.output))
    except (ValueError, OSError, ET.ParseError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
