#!/usr/bin/env python3
"""
Summarise the request timings of one llama-server log, offline.

  python3 local_perf_summary.py LOG
  {"n": ..., "median_total_ms": ..., "median_eval_tps": ...}

n counts the requests with a "total time" line. median_eval_tps is the median of the
generation "eval time" speeds (not "prompt eval time"). Every request in the log is
counted, warm-up included. Medians are null when the log has no such line.
"""
import argparse
import json
import re
import statistics
import sys

NUMBER = r'([0-9]+(?:\.[0-9]+)?)'
TOTAL = re.compile(r'\|\s+total time =\s*' + NUMBER + r' ms')
EVAL = re.compile(r'\|\s+eval time =.*?' + NUMBER + r' tokens per second')


def summarize(lines):
    """Return n and the two medians of the timing lines of a llama-server log."""
    totals, speeds = [], []
    for line in lines:
        total, speed = TOTAL.search(line), EVAL.search(line)
        if total:
            totals.append(float(total[1]))
        if speed:
            speeds.append(float(speed[1]))
    return {'n': len(totals),
            'median_total_ms': statistics.median(totals) if totals else None,
            'median_eval_tps': statistics.median(speeds) if speeds else None}


def main(argv=None):
    """Print the summary of the log named on the command line; 1 if it has no timing."""
    parser = argparse.ArgumentParser(description='Summarise llama-server request timings.')
    parser.add_argument('log', help='llama-server log file')
    path = parser.parse_args(argv).log
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            result = summarize(f)
    except OSError as error:
        parser.error(f'cannot read {path}: {error}')
    print(json.dumps(result))
    return 0 if result['n'] else 1


if __name__ == '__main__':
    sys.exit(main())
