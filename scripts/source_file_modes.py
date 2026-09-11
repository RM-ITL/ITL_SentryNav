"""交付文件模式独立于挂载盘：含解释器声明的脚本为 0755，其余文件为 0644。"""

MODE_POLICY = 'shebang-755-otherwise-644-v1'


def canonical_mode(path):
    with path.open('rb') as stream:
        return 0o755 if stream.read(2) == b'#!' else 0o644
