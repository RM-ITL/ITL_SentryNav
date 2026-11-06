#!/usr/bin/env python3
"""Index configuration and declaration sources without running ROS or launch code.

This is a source index, not a resolved runtime parameter dump. C++ declarations
are lexical candidates; expressions/macros and external defaults need review.
"""
import argparse
import ast
from collections import Counter
import json
from pathlib import Path
import re
import subprocess

import yaml

PACKAGES = ('sentry_bringup', 'sentry_sensor_pipeline', 'sentry_localization',
            'sentry_description', 'point_lio', 'loam_interface', 'terrain_analysis',
            'terrain_analysis_ext', 'sisyphus_nav', 'pb_nav2_plugins',
            'sentry_frame_adapter', 'sentry_bridge', 'sentry_simulation', 'sentry_odin_overlay')


def leaves(value, prefix=''):
    if isinstance(value, dict):
        for key, child in value.items():
            yield from leaves(child, (prefix+'.' if prefix else '')+str(key))
    else:
        yield prefix, value


def inventory(root, package=None):
    root = Path(root).resolve()
    files, declarations, errors = [], [], []
    packages = (package,) if package else PACKAGES
    candidates = []
    for name in packages:
        base = root/'src'/name
        candidates += [p for p in base.rglob('*') if p.is_file() and
                       not any(part in {'build','install','log','.git','__pycache__','archive'} for part in p.relative_to(base).parts)]
    # Shared root configuration is included even with a package filter: it is no
    # longer physically owned by one package. This indexes files, never loads them
    # as runtime overrides or infers that every file is active in a chosen entry.
    candidates += [p for p in (root/'config').rglob('*') if p.is_file()]
    for path in sorted(set(candidates)):
        relative = path.relative_to(root).as_posix()
        if path.suffix in ('.yaml','.yml','.json') and any(x in path.parts for x in ('config','config_sources','machines')):
            try:
                data = json.loads(path.read_text()) if path.suffix=='.json' else yaml.safe_load(path.read_text())
                role = 'composition_fragment' if 'config_sources' in path.parts else 'config_file'
                files.append({'path':relative,'role':role,'values':dict(leaves(data))})
            except (OSError,ValueError,yaml.YAMLError) as error:errors.append({'path':relative,'error':str(error)})
        elif path.is_relative_to(root/'config') and path.suffix in ('.xml', '.rviz', '.sdf', '.in'):
            files.append({'path':relative, 'role':'native_resource', 'values':{},
                          'size_bytes':path.stat().st_size})
        elif path.name.endswith('.launch.py'):
            try:
                tree=ast.parse(path.read_text())
                for node in ast.walk(tree):
                    if not isinstance(node,ast.Call):continue
                    function=ast.unparse(node.func).split('.')[-1]
                    if function != 'DeclareLaunchArgument' or not node.args:continue
                    name=node.args[0]
                    if not isinstance(name,ast.Constant) or not isinstance(name.value,str):continue
                    default=next((x.value for x in node.keywords if x.arg=='default_value'),None)
                    declarations.append({'path':relative,'line':node.lineno,'kind':'launch_argument',
                                         'name':name.value,'default_expression':ast.unparse(default) if default else '<required>'})
            except (OSError,SyntaxError) as error:errors.append({'path':relative,'error':str(error)})
        elif path.suffix in ('.cpp','.hpp','.h','.cc') and 'test' not in path.parts:
            text=path.read_text(errors='replace')
            for match in re.finditer(r'\bdeclare_parameter(?:\s*<[^;()]*>)?\s*\(\s*"([^"\n]+)"',text):
                line=text.count('\n',0,match.start())+1
                snippet=' '.join(text[match.start():].splitlines()[:3])[:300]
                declarations.append({'path':relative,'line':line,'kind':'cpp_declaration_candidate',
                                     'name':match.group(1),'expression_excerpt':snippet})
    try:head=subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True).strip()
    except subprocess.CalledProcessError:head=None
    return {'workspace':str(root),'git_head':head,'packages':packages,
            'shared_root_config_included':True,
            'boundary':'Source index only (including shared root config even with a package filter). '
                       'Launch declarations are not effective ROS parameters; '
                       'C++ results are lexical candidates. Runtime snapshots remain authoritative.',
            'files':files,'declarations':declarations,'errors':errors}


def markdown(result):
    lines=['# 参数来源索引','',result['boundary'],'',f"源码目录：`{result['workspace']}`",'',
           '## 配置文件','', '| 文件 | 类型 | 叶项数 |','|---|---|---:|']
    for row in result['files']:lines.append(f"| `{row['path']}` | {row['role']} | {len(row['values'])} |")
    lines += ['', '## 启动参数与节点声明', '', '| 文件:行 | 类型 | 参数 | 默认值/源码表达式 |','|---|---|---|---|']
    for row in result['declarations']:
        value=row.get('default_expression',row.get('expression_excerpt','')).replace('|','\\|')
        lines.append(f"| `{row['path']}:{row['line']}` | {row['kind']} | `{row['name']}` | `{value}` |")
    return '\n'.join(lines)+'\n'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--package',choices=PACKAGES)
    parser.add_argument('--format',choices=('json','markdown'),default='json')
    args=parser.parse_args()
    result=inventory(args.workspace,args.package)
    print(markdown(result) if args.format=='markdown' else json.dumps(result,ensure_ascii=False,indent=2))
    return int(bool(result['errors']))


if __name__=='__main__':raise SystemExit(main())
