"""Standalone figures and a short report for navigation evidence."""

from pathlib import Path
import math

import numpy as np

from .navigation_math import TransformSeries, match_grid


def render(report, data, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    from matplotlib.transforms import Affine2D

    output = Path(output)
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    poses = report['poses']
    for axis, label in (('x', 'odom x'), ('y', 'odom y')):
        axes[0].plot([row['t'] for row in poses], [row[axis] for row in poses], label=label)
    axes[0].set_ylabel('position (m)')
    for topic in ('/cmd_vel_nav2_result', '/cmd_vel', '/chassis/state'):
        rows = report['commands'][topic]
        if rows:
            axes[1].plot([row['t'] for row in rows], [math.hypot(row['vx'], row['vy']) for row in rows], label=topic)
    axes[1].set_ylabel('planar command (m/s)')
    cells = report['costmaps']
    axes[2].plot([row['t'] for row in cells], [row['center_cost'] for row in cells], '.-', markersize=2, label='recorded centre cost')
    axes[2].set_ylim(-5, 260)
    axes[2].set_ylabel('cell cost')
    gate = report['gate']
    axes[3].step([row['t'] for row in gate], [int(row['healthy'] and not row['degraded']) for row in gate],
                 where='post', label='reported gate health')
    axes[3].set_ylabel('gate health')
    axes[3].set_xlabel('seconds from stable selected-topic origin')
    for ax in axes:
        ax.grid(alpha=.3)
        if ax.lines:
            ax.legend(loc='upper right')
        for interval in report['controller_intervals']:
            ax.axvspan(interval['start'], interval['end'], color='red' if interval['outcome'] == 'canceled_log' else 'green', alpha=.06)
    fig.suptitle(Path(report['run']).name.replace('$', '\\$'))
    fig.tight_layout()
    fig.savefig(output / 'timeline.png', dpi=130)
    fig.savefig(output / 'timeline.svg')
    plt.close(fig)

    transforms = TransformSeries(data['transforms'], report['options']['max_tf_age'])
    images = []
    for index, window in enumerate(report['windows'][:4], 1):
        start, end = window['start'], window['end']
        middle = report['t0_unix'] + (start+end)/2
        grid = match_grid(data['grids']['/local_costmap/costmap_raw'], middle,
                          report['options']['max_map_age'], report['options']['causal_maps'])
        selected = [row for row in data['poses'] if start <= row['t'] <= end]
        frame = grid.frame if grid else (selected[0]['frame'] if selected else None)
        fig, ax = plt.subplots(figsize=(7, 7))
        unknown_shown = [False]

        def draw_grid(layer, cmap, alpha):
            if layer is None or frame is None:
                return None
            conversion = transforms.lookup(layer.frame, frame, middle)
            if conversion is None:
                return None
            origin = conversion.compose(layer.origin)
            affine = Affine2D().rotate(origin.yaw).translate(origin.x, origin.y) + ax.transData
            values = layer.data
            if not layer.static:
                values = np.ma.masked_where((values == 0) | (values == 255), values)
            artist = ax.imshow(values, origin='lower', extent=[0, layer.data.shape[1]*layer.resolution,
                      0, layer.data.shape[0]*layer.resolution], transform=affine, cmap=cmap,
                      vmin=0, vmax=100 if layer.static else 254, alpha=alpha, interpolation='nearest')
            unknown = layer.data == (-1 if layer.static else 255)
            if unknown.any():
                unknown_shown[0] = True
                ax.imshow(np.ma.masked_where(~unknown, np.zeros_like(layer.data)),
                          origin='lower', extent=[0, layer.data.shape[1]*layer.resolution,
                          0, layer.data.shape[0]*layer.resolution], transform=affine,
                          cmap=ListedColormap(['lightgray']), vmin=0, vmax=1, interpolation='nearest')
            return artist

        static = [layer for layer in data['grids']['/map'] if layer.bag_stamp <= middle]
        draw_grid(max(static, key=lambda layer: layer.bag_stamp) if static else None, 'Greys', .45)
        cost_image = draw_grid(grid, 'YlOrRd', .7)
        if cost_image is not None:
            fig.colorbar(cost_image, ax=ax, fraction=.046, pad=.04, label='recorded local cost')
        points = []
        for pose in selected:
            transform = transforms.lookup(pose['frame'], frame, pose['stamp']) if frame else None
            if transform:
                points.append(transform.apply([pose['x'], pose['y']]))
        if points:
            xy = np.asarray(points)
            ax.plot(xy[:, 0], xy[:, 1], 'b.-', markersize=3, label='LIO positions')
            ax.set_xlim(xy[:, 0].min()-1, xy[:, 0].max()+1)
            ax.set_ylim(xy[:, 1].min()-1, xy[:, 1].max()+1)
        plans = [plan for plan in data['plans'] if start-.5 <= plan['t'] <= end and plan['points']]
        for plan_index, plan in enumerate(plans[::max(1, len(plans)//5)]):
            transform = transforms.lookup(plan['frame'], frame, plan['stamp']) if frame else None
            if transform:
                xy = transform.apply(plan['points'])
                ax.plot(xy[:, 0], xy[:, 1], color='green', alpha=.4, label='recorded plans' if plan_index == 0 else None)
        if plans and frame:
            transform = transforms.lookup(plans[-1]['frame'], frame, plans[-1]['stamp'])
            if transform:
                ax.scatter(*transform.apply(plans[-1]['points'][-1]), marker='*', color='magenta', s=140, label='latest plan endpoint')
        if not points:
            ax.text(.5, .5, 'No aligned odometry in this window', ha='center', transform=ax.transAxes)
        ax.set_aspect('equal')
        ax.grid(alpha=.3)
        handles, labels = ax.get_legend_handles_labels()
        if unknown_shown[0]:
            handles.append(Patch(facecolor='lightgray', label='unknown cells'))
        if handles:
            ax.legend(handles=handles)
        map_time = f'{grid.stamp-report["t0_unix"]:.2f}s' if grid else 'unavailable'
        ax.set_title(f'{start:.2f}–{end:.2f}s; one costmap at {map_time}')
        ax.set_xlabel((frame or 'unknown frame') + ' x (m)')
        ax.set_ylabel((frame or 'unknown frame') + ' y (m)')
        fig.tight_layout()
        name = f'spatial_{index:02d}.png'
        fig.savefig(output / name, dpi=130)
        plt.close(fig)
        images.append(name)
    return ['timeline.png', 'timeline.svg', *images]


def markdown(report, artifacts):
    def show(value):
        if value is None:
            return '缺失'
        if isinstance(value, float):
            return f'{value:.4g}'
        if isinstance(value, list):
            return '[' + ', '.join(show(item) for item in value) + ']'
        return str(value)
    lines = ['# 导航录包分析', '',
             f'数据：{Path(report["run"]).name}', '',
             f'时间原点：{report["t0_utc"]}；记录范围约 {report["duration_s"]:.2f} s。', '',
             f'原始话题检查：{report["raw_topics_complete"]}；导航话题检查：{report["navigation_topics_complete"]}。',
             f'源文件检查前后 SHA 一致：{report["source_hashes_unchanged"]}。', '',
             '控制区间来自 controller 日志，与 action UUID 分开记录；没有恢复缺失的 action 消息。', '',
             '| 区间 / s | 日志结果 | 指令变向 >90° | 末次路径终点距离 / m | 车心代价值范围 |',
             '|---|---|---:|---:|---|']
    for row in report['controller_intervals']:
        lines.append(f'| {row["start"]:.2f}–{row["end"]:.2f} | {row["outcome"]} | '
                     f'{show(row["command"]["reversals_gt90"])} | {show(row["last_plan_endpoint_distance_m"])} | {show(row["center_cost_range"])} |')
    lines += ['', '| 分析窗口 / s | LIO 净位移 / m | Nav2 速度 P10/P50/P90 | 末级零速比例 | 路径最高代价范围 |',
              '|---|---:|---|---:|---|']
    for row in report['windows']:
        position = row['position'] or {}
        lines.append(f'| {row["start"]:.2f}–{row["end"]:.2f} | {show(position.get("net_displacement_m"))} | '
                     f'{show(row["commands"]["/cmd_vel_nav2_result"]["speed_percentiles"])} | '
                     f'{show(row["commands"]["/cmd_vel"]["zero_fraction"])} | {show(row["path_max_cost_range"])} |')
    lines += ['', f'完整指标、覆盖数量、缺失值和逐样本时间差见 [analysis.json](analysis.json)。',
              f'实录 odom.twist 最大绝对值：{show(report["odom_twist_abs_max"])}；不能据零 twist 判断车辆静止。', '']
    lines += ['- ' + warning for warning in report['warnings']]
    lines += ['', '空间图是窗口中的一次代价图与路径/位姿对照，不是控制器内部输入或全窗口障碍叠加。',
              '最近栅格匹配可能使用稍后的样本；JSON 保留有符号时间差。距离到格中心，不是车辆碰撞余量。',
              '不自动识别椅子、低物或鬼影，不据此宣称避障和运动安全通过。', '']
    for image in artifacts:
        if image.endswith('.png'):
            lines += [f'![{image}]({image})', '']
    return '\n'.join(lines) + '\n'
