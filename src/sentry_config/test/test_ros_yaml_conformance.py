"""Real Humble parser comparison on a localhost-only, hardware-free node."""
import os
from pathlib import Path
import sys

import pytest
import rclpy
from rclpy.context import Context

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config.ros_yaml import parse, resolve_layers, dump


@pytest.mark.parametrize('layers', [
    ['/probe: {ros__parameters: {flag: false, integer: 0, number: 0.0, text: "off"}}'],
    ['/**: {ros__parameters: {a: [1, 2], value: 1}}',
     '/probe: {ros__parameters: {a: [3], value: 0.3}}'],
    ['/probe: {ros__parameters: {exp: 1e-3, octal: 012, hex: 0x10, off_value: off, null_value: null}}'],
    ['ns: {probe: {ros__parameters: {a: {b: 0.2}, strings: ["yes", "1e-3"], flags: [true, false]}}}'],
])
def test_native_parser_matches_supported_subset(tmp_path, monkeypatch, layers):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1'); monkeypatch.setenv('ROS_DOMAIN_ID','216')
    namespace = '/ns' if layers[0].startswith('ns:') else ''
    fqn = namespace + '/probe'
    expected, _ = resolve_layers([(str(i),parse(text)) for i,text in enumerate(layers)], [fqn])
    paths=[]
    for i,text in enumerate(layers):
        p=tmp_path/f'{i}.yaml';p.write_text(text);paths.append(p)
    ctx=Context();node=None
    try:
        rclpy.init(args=[],context=ctx)
        node=rclpy.create_node('probe',namespace=namespace,context=ctx,
            cli_args=['--ros-args',*[x for p in paths for x in ('--params-file',str(p))]],
            automatically_declare_parameters_from_overrides=True)
        for name,value in expected[fqn].items():
            actual=node.get_parameter(name).value
            assert type(actual) is type(value) and actual == value
    finally:
        if node is not None:node.destroy_node()
        if ctx.ok():ctx.shutdown()


def test_emitted_strings_do_not_become_booleans_or_numbers(tmp_path,monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1');monkeypatch.setenv('ROS_DOMAIN_ID','216')
    data={'/probe':{'off':'off','exp':'1e-3','quoted_list':['true','012'], 'multiline':'first\nsecond'}}
    p=tmp_path/'emitted.yaml';p.write_text(dump(data));ctx=Context();node=None
    try:
        rclpy.init(args=[],context=ctx)
        node=rclpy.create_node('probe',context=ctx,cli_args=['--ros-args','--params-file',str(p)],
                               automatically_declare_parameters_from_overrides=True)
        assert {key:node.get_parameter(key).value for key in data['/probe']}==data['/probe']
    finally:
        if node is not None:node.destroy_node()
        if ctx.ok():ctx.shutdown()
