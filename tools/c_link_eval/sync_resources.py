"""Host memory guard for the sync trials. Reads /proc/meminfo only; no ROS, network or motion.

Any value that cannot be read or trusted is a refusal (fail closed).
"""
# 12-30 mock350_4 때 WSL 여유 메모리가 약 300 MB, 스왑 잔량이 0이었다. 여유가 부족하면 시험을 막거나 멈추려고 둔다.
# 한도는 C가 이 시험 PC에 맞춰 임의로 정한 값이며 다른 파트와 합의한 기준이 아니다.
# 통신 시간 초과는 여유 메모리가 충분할 때도 있었으므로, 통과해도 지연이 없다는 뜻은 아니다.
import math

MEMINFO = '/proc/meminfo'
MIN_AVAILABLE_MIB = 8192
MAX_SWAP_USED_MIB = 2048
MAX_SWAP_USED_RATIO = 0.5
KEYS = ('available_mib', 'swap_used_mib', 'swap_total_mib')
_FIELDS = ('MemAvailable', 'SwapTotal', 'SwapFree')


def snapshot(path=MEMINFO):
    """Return available_mib, swap_used_mib and swap_total_mib as floats."""
    kib = {}
    try:
        with open(path, encoding='ascii') as source:
            for line in source:
                name, _, rest = line.partition(':')
                if name not in _FIELDS:
                    continue
                parts = rest.split()
                if name in kib or len(parts) != 2 or parts[1] != 'kB' or not parts[0].isdigit():
                    raise RuntimeError(f'unreadable {name} in {path}')
                kib[name] = int(parts[0])
    except (OSError, ValueError) as error:
        raise RuntimeError(f'cannot read {path}: {error}') from error
    missing = [name for name in _FIELDS if name not in kib]
    if missing:
        raise RuntimeError(f'{path} lacks {", ".join(missing)}')
    if kib['SwapFree'] > kib['SwapTotal']:
        raise RuntimeError(f'{path} reports SwapFree above SwapTotal')
    return {
        'available_mib': kib['MemAvailable'] / 1024,
        'swap_used_mib': (kib['SwapTotal'] - kib['SwapFree']) / 1024,
        'swap_total_mib': kib['SwapTotal'] / 1024,
    }


def check(sample):
    """Raise RuntimeError unless the sample leaves enough memory headroom."""
    try:
        values = [sample[key] for key in KEYS]
    except (KeyError, TypeError, IndexError) as error:
        raise RuntimeError(f'resource sample lacks {error}') from error
    for key, value in zip(KEYS, values):
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or value < 0:
            raise RuntimeError(f'resource sample {key} is not a usable number: {value!r}')
    available, swap_used, swap_total = values
    if swap_used > swap_total:
        raise RuntimeError(f'swap used {swap_used:.0f} MiB exceeds swap total {swap_total:.0f} MiB')
    if available < MIN_AVAILABLE_MIB:
        raise RuntimeError(f'available memory {available:.0f} MiB is below {MIN_AVAILABLE_MIB} MiB')
    if swap_used >= MAX_SWAP_USED_MIB:
        raise RuntimeError(f'swap used {swap_used:.0f} MiB is at or above {MAX_SWAP_USED_MIB} MiB')
    if swap_total > 0 and swap_used / swap_total >= MAX_SWAP_USED_RATIO:
        raise RuntimeError(
            f'swap used {swap_used:.0f} of {swap_total:.0f} MiB is at or above '
            f'{MAX_SWAP_USED_RATIO:.0%}')
