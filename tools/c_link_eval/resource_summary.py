#!/usr/bin/env python3
"""
Summarize a resources.jsonl memory log in one pass. Reads the one file only.

  python3 tools/c_link_eval/resource_summary.py RUN/resources.jsonl [--start S --end S]

Accepts the {t, rss} and {seconds, rss_mib} sample formats, all sizes in MiB. A file with
a missing or unusable sample is refused as a whole (exit 2), no partial summary is printed.

- RSS peak per group, and of the per-sample sum (not the sum of the group peaks). Shared
  pages count once per process, so a sum can exceed the memory really used.
- Slope (MiB/min) is a least squares fit over the samples with S <= time <= E. Samples where
  the group reports 0 (exited or not started) are left out of its fit.
- A group may appear late, but once seen it must be in every later sample.
"""
import argparse
import json
import math
import sys

FORMATS = (('t', 'rss'), ('seconds', 'rss_mib'))
MEMORY = ('available_mib', 'swap_used_mib', 'swap_total_mib')
MAX_LINE = 64 * 1024        # bounds the memory use, a real sample is a few hundred bytes


class Fit:
    """Running least squares line, constant memory."""

    def __init__(self):
        """Start an empty fit."""
        self.n = 0
        self.first = self.last = None
        self.mean_x = self.mean_y = self.sxx = self.sxy = 0.0

    def add(self, x, y):
        """Add one point."""
        self.n += 1
        self.first = x if self.first is None else self.first
        self.last = x
        dx = x - self.mean_x
        self.mean_x += dx / self.n
        self.mean_y += (y - self.mean_y) / self.n
        self.sxx += dx * (x - self.mean_x)
        self.sxy += dx * (y - self.mean_y)

    def result(self):
        """Return the slope per minute, None if undefined, and the range used."""
        slope = 60.0 * self.sxy / self.sxx if self.n > 1 and self.sxx > 0 else None
        # An overflowed sum could also give a plausible looking 0, so check the sums too.
        if not all(map(math.isfinite, (self.sxx, self.sxy, slope or 0.0))):
            raise ValueError('numeric overflow in the slope')
        return dict(slope_mib_per_min=slope, slope_samples=self.n,
                    slope_first_s=self.first, slope_last_s=self.last)


def _unique(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError('duplicate key')
    return result


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} is not a finite number >= 0: {value!r}')
    try:
        number = float(value)
    except OverflowError:
        raise ValueError(f'{name} is too large for a float') from None
    if not math.isfinite(number) or number < 0:
        raise ValueError(f'{name} is not a finite number >= 0: {number!r}')
    return number


def parse(line):
    """Return (format, time, {group: rss}, memory) of one complete line, or raise."""
    if not line.endswith('\n'):
        raise ValueError('line is cut off or longer than the limit')
    row = json.loads(line, object_pairs_hook=_unique)
    if not isinstance(row, dict):
        raise ValueError('sample is not an object')
    found = [pair for pair in FORMATS if pair[0] in row or pair[1] in row]
    if len(found) != 1:
        raise ValueError('expected exactly one of t/rss or seconds/rss_mib')
    time_key, rss_key = found[0]
    missing = [key for key in (time_key, rss_key, *MEMORY) if key not in row]
    if missing:
        raise ValueError(f'sample lacks {", ".join(missing)}')
    if not isinstance(row[rss_key], dict):
        raise ValueError(f'{rss_key} is not an object')
    groups = {name: _number(value, f'rss of {name}') for name, value in row[rss_key].items()}
    if not math.isfinite(sum(groups.values())):
        raise ValueError('numeric overflow in the RSS sum')
    memory = {key: _number(row[key], key) for key in MEMORY}
    if memory['swap_used_mib'] > memory['swap_total_mib']:
        raise ValueError('swap used exceeds swap total')
    return found[0], _number(row[time_key], time_key), groups, memory


def summarize(stream, start=0.0, end=math.inf, max_gap=None):
    """Return the summary of an open text stream. ValueError names the bad line."""
    count = in_window = 0
    kind = previous = None
    peaks, fits, total = {}, {}, Fit()
    total_peak = swap_peak = 0.0
    first_available = last_available = None
    min_available = math.inf
    members, mixed = None, False
    for number, line in enumerate(iter(lambda: stream.readline(MAX_LINE), ''), 1):
        try:
            this, now, groups, memory = parse(line)
            if kind not in (None, this):
                raise ValueError('sample format changed')
            if previous is not None and now <= previous:
                raise ValueError('time does not increase')
            if previous is not None and max_gap is not None and now - previous > max_gap:
                raise ValueError(f'gap of {now - previous:.3f} s exceeds {max_gap} s')
            gone = [name for name in peaks if name not in groups]
            if gone:
                raise ValueError(f'group missing from sample: {", ".join(gone)}')
        except (ValueError, RecursionError) as error:
            raise ValueError(f'line {number}: {error}') from None
        kind, previous = this, now
        count += 1
        first_available = memory['available_mib'] if count == 1 else first_available
        last_available = memory['available_mib']
        min_available = min(min_available, last_available)
        swap_peak = max(swap_peak, memory['swap_used_mib'])
        combined = sum(groups.values())
        total_peak = max(total_peak, combined)
        for name, value in groups.items():
            peaks[name] = max(peaks.get(name, 0.0), value)
            fits.setdefault(name, Fit())
        if not start <= now <= end:
            continue
        in_window += 1
        for name, value in groups.items():
            if value > 0:
                fits[name].add(now, value)
        if combined > 0:
            total.add(now, combined)
            active = frozenset(name for name, value in groups.items() if value > 0)
            mixed = mixed or members not in (None, active)
            members = active
    if not count:
        raise ValueError('no samples')
    if not peaks:
        raise ValueError('no RSS group in any sample')
    if not in_window:
        raise ValueError('no sample in the slope window')
    return dict(
        samples=count, last_time_s=previous,
        window=dict(start_s=start, end_s=None if end == math.inf else end, samples=in_window),
        groups={name: dict(peak_rss_mib=peaks[name], **fits[name].result()) for name in peaks},
        # groups_changed: a group started or stopped in the window, so the sum slope
        # includes that step and is not a growth rate.
        total=dict(peak_rss_mib=total_peak, groups_changed=mixed, **total.result()),
        available_mib=dict(start=first_available, min=min_available, end=last_available),
        swap_used_peak_mib=swap_peak)


def main(argv=None):
    """Run the command line, return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('path')
    parser.add_argument('--start', type=float, default=0.0, help='slope window start, seconds')
    parser.add_argument('--end', type=float, default=math.inf, help='slope window end, seconds')
    parser.add_argument('--max-gap', type=float,
                        help='also refuse samples further apart than this, seconds')
    args = parser.parse_args(argv)
    if not (math.isfinite(args.start) and 0 <= args.start < args.end):
        parser.error('need 0 <= start < end')
    if args.max_gap is not None and not (math.isfinite(args.max_gap) and args.max_gap > 0):
        parser.error('--max-gap must be positive')
    try:
        with open(args.path, encoding='utf-8', newline='') as stream:
            result = summarize(stream, args.start, args.end, args.max_gap)
    except (OSError, ValueError) as error:
        print(f'resource_summary: {error}', file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
