"""验证预检报告并生成失败摘要，不改变任何运行状态。"""

import json


def failures(report):
    if not isinstance(report, dict) or type(report.get('软件预检通过')) is not bool:
        raise ValueError('预检 JSON 缺少布尔结果')
    checks = report.get('检查')
    if not isinstance(checks, list) or not checks:
        raise ValueError('预检 JSON 缺少非空检查清单')
    for check in checks:
        if (not isinstance(check, dict) or not isinstance(check.get('项目'), str)
                or type(check.get('通过')) is not bool or '详情' not in check):
            raise ValueError('预检 JSON 的检查项格式非法')
    if report['软件预检通过'] != all(check['通过'] for check in checks):
        raise ValueError('预检 JSON 的总结果与逐项结果矛盾')
    return [check for check in checks if not check['通过']]


def format_failures(checks):
    return '\n'.join('[失败] '+check['项目']+'\n  '+
        json.dumps(check['详情'], ensure_ascii=False, sort_keys=True) for check in checks)
