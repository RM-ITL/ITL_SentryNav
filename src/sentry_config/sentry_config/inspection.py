"""Display-only views of frozen plans. Never resolve today's configuration or query ROS."""
import copy
import json

from .data import configuration_info


def _trace_effect(trace):
    """provenance 行可为 dict（含 effect 键）或 yaml 层链 list；两形态都读。"""
    if isinstance(trace, dict):
        return trace.get('effect')
    if isinstance(trace, list):
        for row in trace:
            if isinstance(row, dict) and row.get('effect'):
                return row['effect']
    return None


def parameter_report(plan, role, node, parameter):
    data = plan.document
    if role not in data['processes'] or node not in data['processes'][role]['nodes']:
        raise ValueError('Unknown role/node in fixed plan: ' + role + ' ' + node)
    process = data['processes'][role]
    values = process['nodes'][node]
    default = data.get('defaults', {}).get(node, {}).get(parameter)
    if parameter not in values and default is None:
        raise ValueError('Unknown parameter in fixed plan: ' + node + ':' + parameter)
    value = values[parameter] if parameter in values else default['value']
    trace = copy.deepcopy(process['provenance'].get(node, {}).get(parameter, {}))
    sources = []
    configuration = configuration_info(data)
    native_path = node.lstrip('/').replace('/', '.') + '.ros__parameters.' + parameter

    def collect(row):
        if isinstance(row, list):
            for child in row:
                collect(child)
            return
        if not isinstance(row, dict):
            return
        if 'maintenance_source' in row:
            sources.append(row['maintenance_source'])
        doc = row.get('documentation')
        if isinstance(doc, dict) and doc.get('file'):
            explicit = configuration['config_origin'] == 'explicit_file'
            prefix = 'explicit_tuning_source/' if explicit else 'factory_tuning_source/'
            identity = data['inputs'].get(prefix + doc['file']) or data['inputs'].get('config/' + doc['file'], {})
            if doc['file'] == 'tuning.yaml' and configuration.get('input_id'):
                identity = data['inputs'][configuration['input_id']]
            # Use only recorded identities. Modular sources must not be labelled as the
            # entry file, and an old bundle must not reopen today's configuration.
            file = identity['path'] if explicit and identity else 'config/' + doc['file']
            sources.append(dict(doc, file=file, snapshot_path=identity.get('path'),
                                origin='explicit_file' if explicit else
                                'source' if data['mode'] == 'source_preview' else 'installed_copy'))
        if 'file' in row and 'sha256' in row and 'maintenance_source' not in row and 'layer' not in row:
            # Hash-bound Nav2 sidecars record logical fragment names, not an editable install path.
            if '/' not in row['file'] and row['file'].endswith('.yaml'):
                sources.append(dict(file='src/sisyphus_nav/config_sources/' + row['file'],
                                    key=native_path, sha256=row['sha256'], origin='not_installed',
                                    snapshot_path=None, line=None, excerpt=''))
        for key, child in row.items():
            if key not in ('maintenance_source', 'documentation'):
                collect(child)

    collect(trace)
    unique = {json.dumps(row, sort_keys=True): row for row in sources}
    inactive = data.get('inactive', {}).get(node, {}).get(parameter)
    return dict(role=role, node=node, parameter=parameter, value=value,
                status='inactive_input' if inactive else 'certified_default' if parameter not in values else 'explicit_input',
                inactive_reason=inactive, default_contract=default,
                consumed_artifact='parameters/' + role + '.yaml' if parameter in values else None,
                maintenance_sources=list(unique.values()), provenance=trace,
                maintenance_status='recorded' if unique else 'not_recorded_in_this_bundle',
                effect=_trace_effect(trace) or
                       'cold_start_input; runtime update support not certified by this view',
                runtime_observed=False,
                boundary='Frozen launch input/provenance only; not live/READY or proof of algorithm effect.')


def print_parameter(report):
    print(f"{report['role']} | {report['node']}:{report['parameter']} = {report['value']!r}")
    print(f"状态: {report['status']} | 未消费原因: {report['inactive_reason'] or '-'}")
    print(f"固定产物（勿编辑）: {report['consumed_artifact'] or 'version-verified default'}")
    if not report['maintenance_sources']:
        print('本 bundle 未记录可编辑维护源；不读取今天的文件补造旧来源。')
    for source in report['maintenance_sources']:
        print(f"维护源: {source['file']}#{source['key']}")
        if source.get('snapshot_path'):
            print(f"冻结位置: {source['snapshot_path']}:{source.get('line') or '?'} [{source['origin']}]")
        if source['origin'] in ('installed_copy', 'not_installed'):
            print('按该版本的对应维护源修改；不要编辑 install/ 副本或生成物。')
        if source.get('excerpt'):
            print(source['excerpt'])
        if source.get('yaml_line'):
            print(source['yaml_line'].strip())
    trace = report['provenance']
    chain = trace if isinstance(trace, list) else trace.get('history', [])
    for row in chain:
        label = row.get('source', row.get('file', 'registered binding'))
        print(f"来源/派生: {label} = {row.get('value')!r}" +
              (f" ({row['rule']})" if row.get('rule') else ''))
    if isinstance(trace, dict):
        for name, derived in (trace.get('radius_derivation') or {}).items():
            print(f"派生 {name}: {derived['rule']} = {derived['inflation_radius']}")
    print(report['effect'])
    print('运行观察: 未采集；配置合法/入口采用/策略允许/运行观察是四个不同结论。')


def print_plan(report):
    data = report['plan']
    print(f"{data['entry']} | {data['mode']} | {report['support']}")
    print('semantic_sha256: ' + report['semantic_sha256'])
    configuration = report.get('configuration', {})
    if configuration:
        print('编译器: ' + configuration['compiler_origin'] + ' | 数据: ' + configuration['config_origin'])
        if configuration.get('path'):
            print('冻结数据来源: ' + configuration['path'] + ' | SHA256: ' + configuration['sha256'])
    print('入口策略: ' + report['policy']['status'] + ' | 运行健康: 未观察')
    for row in report['policy'].get('checks', []):
        passed = row.get('通过', row.get('supported', True))
        if not passed:
            print('冲突: ' + row.get('项目', row.get('parameter', '?')) + ' | ' +
                  json.dumps(row, ensure_ascii=False, sort_keys=True))
    coverage = report['coverage']
    if 'processes' in coverage:
        print(f"进程/节点/显式参数: {coverage['processes']}/{coverage['nodes']}/{coverage['explicit_parameters']}")
        print('未启用: ' + json.dumps(coverage['disabled_components'], ensure_ascii=False, sort_keys=True))
        print('未采用的预览覆盖: ' + ', '.join(coverage['unused_preview_overrides']))
        for node, keys in coverage['inactive_inputs'].items():
            for key, reason in keys.items():
                print(f'未消费: {node}:{key} ({reason})')
    if data['unresolved']:
        print('未解析: ' + ', '.join(data['unresolved']))
    print('配置与策略检查不是 live/READY；无运行观察或物理安全证明。')
