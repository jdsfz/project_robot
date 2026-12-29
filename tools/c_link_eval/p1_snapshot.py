"""Render a static Korean diagnostic card from a sanitized P1 report."""
import os


def render(report, target, event=None):
    os.environ['QT_QPA_PLATFORM'] = 'offscreen'
    from PyQt5.QtCore import Qt, QRect
    from PyQt5.QtGui import QFont, QPainter, QColor, QPixmap
    from PyQt5.QtWidgets import QApplication

    if target.suffix.lower() != '.png':
        raise ValueError('PNG 경로 필요')
    rows = report['timeline']
    selection = [r for r in rows if r['event'] == event] if event else rows[-1:]
    if len(selection) != 1:
        raise ValueError('표시할 이벤트가 없거나 여러 건입니다')
    row = selection[0]
    app = QApplication.instance() or QApplication([])
    canvas = QPixmap(1400, 780)
    canvas.fill(QColor('#0b1421'))
    p = QPainter(canvas)
    p.setRenderHint(QPainter.Antialiasing)
    white, teal, amber, muted = '#ecf4ff', '#65e3cf', '#ffcb77', '#a1b7d1'

    def text(x, y, width, value, size=20, color=white, bold=False, right=False):
        f = QFont('Noto Sans CJK KR')
        f.setPixelSize(size)
        f.setBold(bold)
        p.setFont(f)
        p.setPen(QColor(color))
        string = str(value) if value is not None else '미확인'
        p.drawText(QRect(x, y, width, 44), Qt.AlignVCenter | (Qt.AlignRight if right else Qt.AlignLeft),
                   p.fontMetrics().elidedText(string, Qt.ElideRight, width))

    def panel(x, y, w, h):
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#162638'))
        p.drawRoundedRect(x, y, w, h, 14, 14)

    def status(val):
        return {True: '정상', False: '단절'}.get(val)

    def number(key, unit):
        val = row[key]
        return f'{val:.3f} {unit}' if type(val) in (float, int) else None

    text(38, 24, 790, 'C    /    통신·임무 진단     ·     Gazebo 기록 재생', 29, white, True)
    text(855, 24, 505, f"AMR 01     /     {row['sim']:.3f} s     /     읽기 전용", 20, teal, True, True)
    panel(36, 90, 1328, 102)
    text(57, 97, 1270, row['reason'] or row['event'], 24, amber, True)
    text(57, 139, 710, row['refusal'] or row['event'], 18, muted)
    text(770, 139, 570, row['mid'], 17, muted, False, True)
    level = row['level']
    battery = f"{level:.1%} · {row['battery']}" if type(level) in (float, int) else row['battery']
    sections = [
        ('01   입력 상태', [('인터넷', status(row['internet_ok'])), ('Pi 간 링크', status(row['link_ok'])),
                          ('CCTV 관측', row['camera']), ('관측 객체 수', row['observation_count']),
                          ('배터리', battery)]),
        ('02   판단 과정', [('API 모델', row['model']), ('API 의견', row['api']),
                         ('로컬 의견', row['local']), ('로컬 요청 누계', row['local_requests']),
                         ('C 적용 정책', row['action'])]),
        ('03   실행 상태', [('임무 단계', row['phase']), ('직진 명령', number('v', 'm/s')),
                         ('회전 명령', number('w', 'rad/s')), ('실측 속력', number('speed', 'm/s')),
                         ('실측 각속도', number('turn', 'rad/s'))])]
    for i, (name, values) in enumerate(sections):
        x = 36 + 448*i
        panel(x, 210, 432, 310)
        text(x+22, 222, 380, name, 22, teal, True)
        for j, (key, value) in enumerate(values):
            y = 271 + 48*j
            color = amber if value in ('단절', 'stale', 'hold', 'disconnected') else white
            text(x+22, y, 150, key, 19, muted)
            text(x+170, y, 239, value, 19, color, True, True)
    panel(36, 538, 1328, 172)
    text(57, 551, 560, '전체 실행 기록    /    '+report['outcome'], 24, white, True)
    text(830, 551, 509, f"기록 {report['samples']}건    ·    임무 ID {len(report['mission_ids'])}개",
         18, muted, False, True)
    goals = ['{}  ·  Nav2 {}  ·  도착 {}'.format(g['point'], g['result'] or '미확인',
              '확인' if g['arrived'] else '미확인') for g in report['goals']]
    text(57, 602, 1280, '      →      '.join(goals) or '목표 기록 없음', 20)
    text(57, 653, 1280, ' / '.join(report['warnings']) or '기록 대조 경고 없음', 18,
         amber if report['warnings'] else muted)
    code = report['trial_exit']
    label = '미기록' if code is None else str(code)
    text(38, 721, 1320, f'위 세 칸은 선택한 시점의 상태입니다. 전체 실행 결과는 마지막 기록까지 대조했습니다.    /    시험기 종료 코드 {label}',
         17, muted)
    p.end()
    with target.open('xb') as stream:
        from PyQt5.QtCore import QBuffer, QIODevice
        buf = QBuffer()
        buf.open(QIODevice.WriteOnly)
        if not canvas.save(buf, 'PNG'):
            raise OSError('PNG 생성 실패')
        stream.write(bytes(buf.data()))
    app.processEvents()
