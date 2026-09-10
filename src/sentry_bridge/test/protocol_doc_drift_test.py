#!/usr/bin/env python3
"""协议文档与三处实现的帧长一致性检查。

同一个帧长写在四个地方：

1. `protocol.hpp` 的 `static_assert(wireSize<T>() == N)`  ← 唯一真源
2. 包内 `PROTOCOL.md` §5 的包型分配表
3. 同文档 §6 的逐包定义标题「整帧 N B」
4. `test/fake_lower_computer.py` 的 `FRAME_LEN`（假下位机必须与真协议同构）

本项目反复踩过"改了一处、另几处没跟上"的坑（2026-08-28 一次性清理了 8 处文档漂移，其中
`sentry_simulation/README.md` 就是同一文件前后两节自相矛盾）。这个检查把那类问题变成红灯。

交付协议随源码分发，缺失直接失败；只有本地 docs/ 架构守卫允许在缺失时 skip。
"""

from __future__ import annotations

import pathlib
import re
import shutil
import subprocess

import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
HPP = PKG / "include" / "sentry_bridge" / "protocol.hpp"
FAKE = PKG / "test" / "fake_lower_computer.py"
DOC = PKG / "PROTOCOL.md"
ARCH = REPO / "docs" / "reference" / "ARCHITECTURE.md"
AGENT_DOC = REPO / "docs" / "CLAUDE.md"
MANIFEST = REPO / "MANIFEST.md"

# 包名 → fake_lower_computer.py 里的常量后缀
PY_ALIAS = {
    "ChassisCmd": "CHASSIS_CMD",
    "GimbalCmd": "GIMBAL_CMD",
    "DecisionCmd": "DECISION_CMD",
    "GimbalState": "GIMBAL_STATE",
    "ShootState": "SHOOT_STATE",
    "LinkStatus": "LINK_STATUS",
    "ChassisState": "CHASSIS_STATE",
}

CDC_ENDPOINT_SIZE = 64


def code_lengths() -> dict[str, int]:
    """真源：protocol.hpp 的编译期断言。"""
    text = HPP.read_text(encoding="utf-8")
    found = {
        match.group(1): int(match.group(2))
        for match in re.finditer(r"wireSize<(\w+)>\(\) == (\d+)", text)
    }
    assert found, "protocol.hpp 里找不到任何 wireSize static_assert"
    return found


def fake_lengths() -> dict[str, int]:
    """假下位机的 FRAME_LEN。只取 FRAME_LEN 块，避免误匹配 TIMEOUT_S 里的秒数。"""
    text = FAKE.read_text(encoding="utf-8")
    block = re.search(r"FRAME_LEN\s*=\s*\{(.*?)\}", text, re.S)
    assert block, "fake_lower_computer.py 里找不到 FRAME_LEN"
    return {
        match.group(1): int(match.group(2))
        for match in re.finditer(r"H_(\w+):\s*(\d+)", block.group(1))
    }


def doc_text() -> str:
    assert DOC.is_file(), f"缺少必须随源码交付的协议：{DOC}"
    return DOC.read_text(encoding="utf-8")


def test_v3_link_status_contract_and_golden_frame():
    text = doc_text()
    hpp = HPP.read_text(encoding="utf-8")
    fake = FAKE.read_text(encoding="utf-8")
    assert "kProtoVersion = 3" in hpp and "PROTO_VERSION = 3" in fake
    assert "proto_version = 3" in text
    payload = bytes.fromhex("B3 0B 03 05 34 12 CD AB FF FF")
    golden = payload + bytes([crc8_from_header()(payload)])
    assert golden.hex(" ").upper() in text
    assert "当前超时" in text and "history_timeout_flags" in text
    block = re.search(r"struct LinkStatus\s*\{(.*?)\};", hpp, re.S).group(1)
    for removed in ("sentry_nav", "low_health", "resupply_done", "die_flag"):
        assert removed not in block
    node = (PKG / "src" / "sentry_bridge_node.cpp").read_text(encoding="utf-8")
    assert "autoaim_msgs::msg::SentryCmd" not in node


def test_b1_layout_is_the_current_27_byte_draft_without_sample_ticks():
    text = doc_text()
    hpp = HPP.read_text(encoding="utf-8")
    fake = FAKE.read_text(encoding="utf-8")
    gimbal_struct = re.search(r"struct GimbalState\s*\{(.*?)\};", hpp, re.S)
    assert gimbal_struct and "sample_ticks" not in gimbal_struct.group(1)
    assert "wireSize<GimbalState>() == 27" in hpp
    assert "H_GIMBAL_STATE: 27" in fake
    assert "0xB1/27" in text and "整帧 27 B" in text
    # The revision note may mention the removed field by name; the active byte-layout
    # table and source must not retain it as a wire field.
    assert "sample_ticks(uint32)" not in text
    assert "26-29" not in text


def test_c_reference_compiles_and_matches_golden_frames(tmp_path):
    text = doc_text()
    code = re.search(r"C 参考实现：\s*```c\n(.*?)```", text, re.S)
    assert code, "交付稿缺少 C CRC 参考实现"
    compiler = shutil.which("cc")
    assert compiler, "协议 C 参考实现验证需要 C 编译器"
    source = tmp_path / "crc_reference.c"
    source.write_text(code.group(1) + r'''
int main(void) {
    const uint8_t first[] = {0xA5, 0x5A};
    const uint8_t b3[] = {0xB3, 0x0B, 0x03, 0x05, 0x34, 0x12, 0xCD, 0xAB, 0xFF, 0xFF};
    return sentry_crc8(first, sizeof(first)) != 0xAC ||
           sentry_crc8(b3, sizeof(b3)) != 0x45;
}
''', encoding="utf-8")
    binary = tmp_path / "crc_reference"
    subprocess.run([compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                    str(source), "-o", str(binary)], check=True, capture_output=True)
    subprocess.run([str(binary)], check=True)


def test_每个包在代码里都有编译期长度断言():
    missing = set(PY_ALIAS) - set(code_lengths())
    assert not missing, f"这些包缺少 static_assert 长度锁定：{sorted(missing)}"


def test_假下位机帧长与协议实现一致():
    code, fake = code_lengths(), fake_lengths()
    for name, expected in code.items():
        alias = PY_ALIAS[name]
        assert alias in fake, f"假下位机 FRAME_LEN 缺少 {name}"
        assert fake[alias] == expected, (
            f"{name} 帧长不一致：protocol.hpp={expected}，fake_lower_computer.py={fake[alias]}。"
            "假下位机必须与真协议字节级同构，否则 pty 回环判据是假通过"
        )


def test_文档包型分配表的帧长与代码一致():
    text = doc_text()
    table = {
        match.group(2): int(match.group(3))
        for match in re.finditer(
            r"\|\s*`(0x[AB][0-9A-F])`\s*\|\s*`?(\w+)`?\s*\|[^|]*\|\s*(\d+)\s*\|", text)
    }
    for name, expected in code_lengths().items():
        assert name in table, f"协议 §5 包型分配表里找不到 {name}"
        assert table[name] == expected, (
            f"{name}：§5 表格写 {table[name]} B，代码是 {expected} B"
        )


def test_文档逐包定义标题的帧长与代码一致():
    text = doc_text()
    headings = {
        match.group(2): int(match.group(3))
        for match in re.finditer(
            r"`(0x[AB][0-9A-F]) (\w+)`（[^）]*整帧 (\d+) B）", text)
    }
    for name, expected in code_lengths().items():
        assert name in headings, f"协议 §6 里找不到 {name} 的「整帧 N B」标题"
        assert headings[name] == expected, (
            f"{name}：§6 标题写 {headings[name]} B，代码是 {expected} B"
        )


def test_所有帧都不超过一个CDC端点():
    """保守**约定**，不是链路限制。

    `wMaxPacketSize=64` 约束的是"单次传输长度不得为它的整数倍"（ZLP，§1.1），**不是帧长**
    —— 更长的传输由主机控制器与设备栈自动切分成多个包。这条约定的实际理由是别去依赖电控固件
    正确处理多包传输：固件若假设"一次 CDC 回调 = 一帧"，超过端点大小就会断帧。
    """
    for name, length in code_lengths().items():
        assert length <= CDC_ENDPOINT_SIZE, (
            f"{name} 整帧 {length} B 超过一个 CDC 端点 {CDC_ENDPOINT_SIZE} B。"
            "这是约定上限而非物理限制（§1.1）；要放宽先让电控确认它做了流式重组"
        )


def test_CRC8占位状态没有被谎报成裁判系统同款():
    """§10 待定项 1 的守卫。

    曾经的注释写「裁判系统同款（多项式 0x31 / 初值 0xFF）」，而实现是 MSB-first、裁判系统那套
    是反射式（LSB-first / 0x8C），两者对同一输入结果不同。那个注释会让双方都以为已经对齐，
    然后每一帧 CRC 失败，现场表现是"串口完全不通"。

    这条测试守的是**表述**：只要 crc8 还是占位实现，注释就必须说清它与裁判系统不等价。
    """
    text = HPP.read_text(encoding="utf-8")
    crc_block = re.search(r"//\s*-{10,}\n(//.*?\n)+?.*?constexpr uint8_t kCrc8Init", text, re.S)
    assert crc_block, "protocol.hpp 里找不到 CRC8 的说明块"
    block = crc_block.group(0)

    assert "不等价" in block, (
        "CRC8 说明块必须写明与裁判系统不等价。若电控已确认对齐，请连同 §4.4 的测试向量"
        "和 codec_test 的向量用例一起改，不要只删这句"
    )
    assert not re.search(r"裁判系统同款", block), (
        "「裁判系统同款」是已被证伪的表述：本实现 MSB-first，裁判系统是反射式（0x8C）。"
        "A5 5A → 本实现 0xAC，裁判系统 0x35"
    )


def crc8_from_header():
    """按 protocol.hpp 里的实际参数与**位序**构造一个等价的 Python CRC8。

    位序靠移位方向识别（`crc << 1` = MSB-first / `crc >> 1` = 反射式）。这个函数只有 6 行，
    正则够用；换成查表实现时本函数会 assert 失败，那正是该重看这一节的时候。
    """
    text = HPP.read_text(encoding="utf-8")
    poly_match = re.search(r"kCrc8Poly\s*=\s*(0x[0-9A-Fa-f]+)", text)
    init_match = re.search(r"kCrc8Init\s*=\s*(0x[0-9A-Fa-f]+)", text)
    assert poly_match and init_match, "protocol.hpp 里找不到 kCrc8Poly / kCrc8Init"
    poly = int(poly_match.group(1), 16)
    init = int(init_match.group(1), 16)
    body = re.search(r"inline uint8_t crc8\([^)]*\)\s*\{(.*?)\n\}", text, re.S)
    assert body, "protocol.hpp 里找不到 crc8 的函数体（改成查表实现了？重看 §4.4）"
    msb = "crc << 1" in body.group(1)
    lsb = "crc >> 1" in body.group(1)
    assert msb != lsb, f"crc8 的移位方向识别不出来，位序无法确定：{body.group(1)!r}"

    def crc8(data: bytes) -> int:
        crc = init
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if msb:
                    crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
                else:
                    crc = (crc >> 1) ^ poly if crc & 1 else crc >> 1
        return crc

    return crc8


def test_文档4_4的CRC测试向量与实现算出来的一致():
    """§4.4 的向量表是交给电控自测的唯一依据，写错了比不写更糟。

    表格里的字节列与结果列都在文档里，这里重新算一遍逐条比对 —— 改了 `crc8` 的参数或位序
    而忘了改表格，这条会红。
    """
    text = doc_text()
    crc8 = crc8_from_header()
    section = re.search(r"### 4\.4 CRC8 参数(.*?)(?=\n## |\n---)", text, re.S)
    assert section, "协议文档里找不到 §4.4"

    # 只取"字节"列能解析成十六进制串的行：| 说明 | 字节 | 本仓 | 裁判系统 |
    rows = re.findall(
        r"\|([^|]*?)\|\s*`?((?:[0-9A-Fa-f]{2}[ ×0-9]*)+)`?\s*\|\s*`(0x[0-9A-Fa-f]{2})`\s*\|",
        section.group(1))
    assert rows, "§4.4 的测试向量表解析不出任何数据行（表格结构变了？）"

    checked = 0
    for label, byte_text, expected in rows:
        # 支持 "00×12" 这种重复写法
        data = bytearray()
        for token in byte_text.split():
            if "×" in token:
                value, count = token.split("×")
                data += bytes([int(value, 16)]) * int(count)
            else:
                data.append(int(token, 16))
        actual = crc8(bytes(data))
        assert actual == int(expected, 16), (
            f"§4.4 向量「{label.strip()}」：文档写 {expected}，"
            f"按 protocol.hpp 的参数算出来是 {actual:#04x}（输入 {bytes(data).hex(' ')}）"
        )
        checked += 1
    assert checked >= 3, f"§4.4 只校验到 {checked} 条向量，至少该有 3 条"


def test_协议引入第二条串口链路时红线文档必须登记第二个owner():
    """红线 1 的守卫（2026-08-31 收窄）。

    这条守的不是"有人违规"，而是**协议改了架构而红线停在旧口径**这件事本身。§1.2 把裁判系统从
    "经电控透传 `0xCF`"改成"直连上位机"之后，第二个串口 owner 就是协议要求的结果；而当时
    `ARCHITECTURE.md`、`docs/CLAUDE.md`、`MANIFEST.md` 三处都还写着「只有一个串口 owner」、
    零提及 `referee_driver`。那种状态下按红线字面写代码的人会做出错误决定。

    规则：协议里存在 §1.2（独立裁判系统链路）⇒ 三处红线真源都必须登记 `referee_driver`。
    哪天退回"电控转发"方案（§1.2 末尾那个前提被推翻），删掉 §1.2 这条也就自动放开。
    """
    doc = doc_text()
    if "### 1.2" not in doc or "/dev/referee" not in doc:
        pytest.skip("协议没有 §1.2 独立裁判系统链路，本守卫不适用")

    for path, label in ((ARCH, "ARCHITECTURE.md §8.1 通信红线"),
                        (AGENT_DOC, "docs/CLAUDE.md 红线 1"),
                        (MANIFEST, "MANIFEST.md 包登记")):
        if not path.exists():
            pytest.skip(f"{path} 不存在（docs/ 不进 git）")
        text = path.read_text(encoding="utf-8")
        assert "referee_driver" in text, (
            f"{label} 里没有 referee_driver。协议 §1.2 已把裁判系统改成直连上位机，"
            "第二个串口 owner 是协议要求的结果 —— 红线必须登记它，否则按红线字面"
            "「只有一个串口 owner」写代码的人会做出错误决定"
        )
        assert "/dev/referee" in text, f"{label} 里没有 /dev/referee 设备节点"

    # 收窄后的实质：不是"只有一个串口"，而是"一个设备一个 owner + 业务节点不碰串口"
    arch = ARCH.read_text(encoding="utf-8")
    assert re.search(r"每条物理链路恰好一个 owner", arch), (
        "ARCHITECTURE.md §8.1 应写明「每条物理链路恰好一个 owner」。"
        "旧口径「比赛主链只有一个串口 owner」已被协议 §1.2 改掉"
    )
    assert "导航、自瞄、决策都不许直接打串口" in arch, (
        "收窄红线不等于放开它：业务节点不碰串口这条实质必须保留"
    )


def test_裁判系统帧头已从协议中移除():
    """裁判系统改为直连上位机（协议 §1.2），0xC* 不再分配。"""
    text = HPP.read_text(encoding="utf-8")
    assert "0xCF" not in text, "protocol.hpp 仍有 0xCF；裁判系统已改直连，见协议 §1.2"
    assert "RefereeRaw" not in text
    fake = FAKE.read_text(encoding="utf-8")
    assert "0xCF" not in fake and "REFEREE" not in fake.upper()


def test_合并写上限不是端点大小的整数倍():
    """协议 §1.1：单次传输长度为 64 整数倍时会踩 ZLP 陷阱。"""
    text = HPP.read_text(encoding="utf-8")
    match = re.search(r"kMaxWriteChunk\s*=\s*(\d+)", text)
    assert match, "protocol.hpp 里找不到 kMaxWriteChunk"
    chunk = int(match.group(1))
    assert chunk % CDC_ENDPOINT_SIZE != 0, (
        f"kMaxWriteChunk={chunk} 是 {CDC_ENDPOINT_SIZE} 的整数倍，会踩 ZLP（协议 §1.1）"
    )
    assert chunk < CDC_ENDPOINT_SIZE, "合并上限应小于端点大小"

    fake = FAKE.read_text(encoding="utf-8")
    fake_match = re.search(r"MAX_WRITE_CHUNK\s*=\s*(\d+)", fake)
    assert fake_match and int(fake_match.group(1)) == chunk, (
        "假下位机的合并上限必须与协议实现一致"
    )


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
