"""Audit observed downstream stamps without discarding out-of-tolerance samples.

Nearest stamps are candidate associations, not proof of message identity. Missing,
ambiguous or reused candidates invalidate the evidence. An upstream stream may
start earlier (e.g. LIO initialization), but every observed downstream sample is
accounted for. This cannot prove identity for an unobservable whole-cycle alias.
"""

import bisect
import math


def match_stamps(downstream, upstream, tolerance_s):
    result = dict(total=len(downstream), source_total=len(upstream), paired=0,
                  unmatched=0, ambiguous=0, reused=0, over_limit=0,
                  invalid_stamps=0, non_increasing=0, coverage=0.0)
    for stamps in (downstream, upstream):
        result['invalid_stamps'] += sum(type(s) is not int or s < 0 for s in stamps)
        if not result['invalid_stamps']:
            result['non_increasing'] += sum(b <= a for a, b in zip(stamps, stamps[1:]))
    if result['invalid_stamps']:
        result['unmatched'] = len(downstream)
        return result, []
    sources = sorted((stamp, index) for index, stamp in enumerate(upstream))
    stamps = [s for s, _ in sources]
    pairs, used = [], set()
    for index, stamp in enumerate(downstream):
        offset = bisect.bisect_left(stamps, stamp)
        candidates = [i for i in (offset - 1, offset) if 0 <= i < len(stamps)]
        if not candidates:
            result['unmatched'] += 1
            continue
        distances = [abs(stamps[i] - stamp) for i in candidates]
        if len(distances) == 2 and distances[0] == distances[1]:
            result['ambiguous'] += 1
        closest = min(candidates, key=lambda i: abs(stamps[i] - stamp))
        source_index = sources[closest][1]
        if source_index in used:
            result['reused'] += 1
        used.add(source_index)
        error_s = (stamp - stamps[closest]) * 1e-9
        result['over_limit'] += abs(error_s) > tolerance_s + 1e-12
        pairs.append((index, source_index, error_s))
    result['paired'] = len(pairs)
    result['coverage'] = len(pairs) / len(downstream) if downstream else 0.0
    return result, pairs


def matching_failures(stats):
    required = ('total', 'paired', 'unmatched', 'ambiguous', 'reused',
                'over_limit', 'invalid_stamps', 'non_increasing', 'coverage')
    if any(key not in stats for key in required):
        return ['missing sample accounting']
    failures = [f'{key}={stats[key]}' for key in required[2:-1] if stats[key]]
    if not math.isfinite(stats['coverage']) or stats['coverage'] < 1.0:
        failures.append('incomplete downstream coverage')
    return failures
