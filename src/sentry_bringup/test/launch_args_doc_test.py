"""锁定 LAUNCH_ARGS.md 与 competition.launch.py 一致。

为什么需要这个测试：本仓的启动命令此前散落在 20 多处文档里，各自复制一份参数。
2026-07-30 的一次核对发现，`world` 的默认值早已从 `corridor` 改成
`full_test_20260719`，但 4 个包 README、5 个 learning 章节和多份 runbook 仍写着
`world:=corridor`——而那个 stem 在仓内不存在，2026-07-26 起会触发缺图 fail-fast，
照着文档敲根本起不来。

漂移的根因是"同一事实有多个副本且无人校验"。所以把参数表收敛成
`LAUNCH_ARGS.md` 一处权威出处，并用本测试把它钉在代码上：改 launch 默认值而不改
文档，测试就红。做法对标 `sentry_simulation` 的 SDF-URDF 几何一致性测试。
"""

import ast
import importlib.util
import re
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from sentry_config import ConfigRepository

PKG_ROOT = Path(__file__).parents[1]
LAUNCH_FILE = PKG_ROOT / "launch" / "competition.launch.py"
DOC_FILE = PKG_ROOT / "LAUNCH_ARGS.md"

# 参数总表的行：| `name` | `default` | 说明 |
_ROW_RE = re.compile(r"^\|\s*`([a-z_0-9]+)`\s*\|\s*`(.*?)`\s*\|")


def _launch_args() -> dict:
    """求值真实声明（含项目配置默认），不启动任何 action 或 ROS 节点。"""
    spec = importlib.util.spec_from_file_location("documented_competition", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Contract documentation follows current source, not a potentially stale installed copy.
    module.ConfigRepository = lambda: ConfigRepository(PKG_ROOT.parents[1] / "config")
    context = LaunchContext()
    declarations = [action for action in module.generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument)]
    args = {action.name: perform_substitutions(context, action.default_value) for action in declarations}
    assert len(args) == len(declarations), "launch 参数不能重复声明"
    declared = set(re.findall(r'DeclareLaunchArgument\(\s*"([a-z_0-9]+)"', LAUNCH_FILE.read_text()))
    assert declared <= args.keys(), "必须覆盖所有顶层声明，不能静默跳过非字面量默认"
    return args


def _doc_args() -> dict:
    """从 LAUNCH_ARGS.md 的「参数总表」一节提取 {参数名: 默认值}。

    只解析该节，避免把其它章节里的表格（例如 profile 选择规则表）误当成参数表。
    """
    text = DOC_FILE.read_text(encoding="utf-8")

    start = text.find("## 参数总表")
    assert start != -1, "LAUNCH_ARGS.md 缺少「## 参数总表」章节标题，本测试靠它定位表格"
    rest = text[start + len("## 参数总表") :]
    end = rest.find("\n## ")
    section = rest if end == -1 else rest[:end]

    args = {}
    for line in section.splitlines():
        match = _ROW_RE.match(line.strip())
        if match:
            name, default = match.groups()
            # 文档里用一对空反引号表示空字符串默认值。
            args[name] = "" if default == '""' else default
    return args


def test_doc_lists_every_launch_argument():
    code = _launch_args()
    doc = _doc_args()

    missing = sorted(set(code) - set(doc))
    extra = sorted(set(doc) - set(code))

    assert not missing, (
        f"competition.launch.py 新增了参数但 LAUNCH_ARGS.md 没写：{missing}。"
        " 请在「参数总表」补一行，格式 `| `名字` | `默认值` | 说明 |`。"
    )
    assert not extra, (
        f"LAUNCH_ARGS.md 里的这些参数在 competition.launch.py 中已不存在：{extra}。"
        " 参数被删除或改名时要同步删掉文档里的行。"
    )


def test_doc_default_values_match_code():
    code = _launch_args()
    doc = _doc_args()

    mismatched = {
        name: (code[name], doc[name])
        for name in sorted(set(code) & set(doc))
        if code[name] != doc[name]
    }

    assert not mismatched, (
        "LAUNCH_ARGS.md 的默认值与 competition.launch.py 不一致 "
        f"（参数名: (代码值, 文档值)）：{mismatched}。"
        " 以代码为准修文档；若是有意改默认值，同时检查 docs/guide/ 与各包 README 是否受影响。"
    )


def test_use_odin_only_controls_a_notice_not_hardware():
    """兼容开关可以提示正确入口，但不能悄悄启用默认隔离的 Odin。"""
    for name in ('competition.launch.py', 'sim_nav.launch.py'):
        tree = ast.parse((LAUNCH_FILE.parent/name).read_text())
        reads = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Name) and node.func.id == 'LaunchConfiguration'
                 and node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == 'use_odin']
        notices = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                   and isinstance(node.func, ast.Name) and node.func.id == 'LogInfo']
        assert len(reads) == 1
        assert any(reads[0] in list(ast.walk(notice)) for notice in notices)
    assert '不启动副链' in DOC_FILE.read_text()


def test_doc_declares_its_own_verification_metadata():
    """guide 体系约定：当前事实类文档必须写明最近核实日期与核实方式。

    没有"核实方式"的文档不算当前事实——这条约定如果不锁，很快就会有人只写日期。
    """
    text = DOC_FILE.read_text(encoding="utf-8")

    assert re.search(r"最近核实：\d{4}-\d{2}-\d{2}", text), (
        "LAUNCH_ARGS.md 缺少「最近核实：YYYY-MM-DD」"
    )
    assert "核实方式：" in text, "LAUNCH_ARGS.md 缺少「核实方式：<可复现的命令>」"
