"""
라즈봇 확장 보드(I2C 0x2b)에서 배터리 전압이 들어 있는 레지스터 찾기. Pi 에서 실행, 읽기만 함.

실행 (Pi, real.launch.py 는 끈 상태로): python3 tools/pi_battery_probe.py
    레지스터 0x00~0x3f 를 1바이트씩 3번(1 s 간격) 읽어 0 이 아닌 값을 표로 보여 줌.
    전압 후보: 1바이트 60~90 (0.1 V 단위라면 6.0~9.0 V, 2S 리튬 배터리 범위) [추정].
    차의 배터리 표시·멀티미터 값과 비교해 맞는 레지스터를 찾는다.
"""
import sys
import time

import smbus

ADDR = 0x2B
REGS = range(0x00, 0x40)


def main():
    bus = smbus.SMBus(1)
    rounds = []
    for _ in range(3):
        row = {}
        for reg in REGS:
            try:
                row[reg] = bus.read_i2c_block_data(ADDR, reg, 1)[0]
            except OSError:
                row[reg] = None
        rounds.append(row)
        time.sleep(1.0)
    print('레지스터  1회  2회  3회  메모')
    for reg in REGS:
        vals = [r[reg] for r in rounds]
        if all(v in (None, 0) for v in vals):
            continue
        note = '전압 후보(×0.1 V)' if all(v is not None and 60 <= v <= 90 for v in vals) else ''
        print(f'0x{reg:02x}    ' + '  '.join(f'{"-" if v is None else v:>4}' for v in vals) + f'  {note}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
