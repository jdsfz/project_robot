"""camera_world 시험. 실제 classroom.sdf 를 읽기만 하고 결과는 tmp_path 에만 쓴다."""

import hashlib
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_world as cw  # noqa: E402,I100

import pytest  # noqa: E402,I100

CLASSROOM = cw.REPO / 'simulation' / 'examples' / 'classroom' / 'classroom.sdf'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sensors(path):
    root = cw.parse(path)
    return {(s.get('name'), (s.findtext('topic') or '').strip()): (s.findtext('update_rate') or '')
            for s in root.iter('sensor')}


def test_real_classroom(tmp_path):
    before = digest(CLASSROOM)
    dest = tmp_path / 'out' / 'classroom_cam20.sdf'
    assert cw.main([str(CLASSROOM), str(dest)]) == 0
    assert digest(CLASSROOM) == before                      # 원본 불변
    old, new = sensors(CLASSROOM), sensors(dest)
    assert old[('camera', cw.TOPIC)] == '15' and new[('camera', cw.TOPIC)] == '20'
    assert {k: v for k, v in old.items() if k != ('camera', cw.TOPIC)} == \
        {k: v for k, v in new.items() if k != ('camera', cw.TOPIC)}
    text = dest.read_text(encoding='utf-8')
    assert '../../models' not in text
    uris = [u.text.strip() for u in cw.parse(dest).iter('uri')]
    local = [u for u in uris if '://' not in u]
    assert len(local) == 13 and all(Path(u).is_absolute() and Path(u).is_file() for u in local)
    assert sum('fuel.gazebosim.org' in u for u in uris) == 4      # 외부 uri 그대로
    assert text.splitlines()[1] == CLASSROOM.read_text(encoding='utf-8').splitlines()[1]  # 주석
    for tag in ('physics', 'max_step_size', 'real_time_factor'):  # 물리 요소 그대로
        a = [e.text for e in cw.parse(CLASSROOM).iter(tag)]
        b = [e.text for e in cw.parse(dest).iter(tag)]
        assert a == b


def test_only_two_kinds_of_line_change(tmp_path):
    dest = tmp_path / 'w.sdf'
    cw.build(CLASSROOM, dest)
    a = CLASSROOM.read_text(encoding='utf-8').splitlines()
    b = dest.read_text(encoding='utf-8').splitlines()
    assert len(a) == len(b)
    diff = [(x, y) for x, y in zip(a, b) if x != y]
    rate = [d for d in diff if '<update_rate>' in d[0]]
    assert len(rate) == 1 and '<update_rate>20</update_rate>' in rate[0][1]
    assert all('<uri>../../models/' in x for x, _ in diff if (x, _) not in rate)


def test_dest_must_be_new(tmp_path):
    dest = tmp_path / 'w.sdf'
    dest.write_text('keep', encoding='utf-8')
    assert cw.main([str(CLASSROOM), str(dest)]) == 2
    assert dest.read_text(encoding='utf-8') == 'keep'


def test_dest_never_in_simulation_or_source(tmp_path):
    with pytest.raises(cw.Refused):
        cw.build(CLASSROOM, CLASSROOM)
    with pytest.raises(cw.Refused):
        cw.build(CLASSROOM, CLASSROOM.parent / 'never_written_cam20.sdf')
    assert not (CLASSROOM.parent / 'never_written_cam20.sdf').exists()


def sdf(sensors_xml, uri='../m.obj'):
    return ('<?xml version="1.0"?>\n<!-- keep me -->\n<sdf version="1.9"><world name="w">'
            f'<model name="r"><link name="l"><visual name="v"><geometry><mesh><uri>{uri}</uri>'
            f'</mesh></geometry></visual>{sensors_xml}</link></model></world></sdf>\n')


CAM = ('<sensor name="camera" type="camera"><always_on>true</always_on>'
       '<update_rate>{rate}</update_rate><topic>{topic}</topic></sensor>')


def make(tmp_path, text):
    d = tmp_path / 'src' / 'w'
    d.mkdir(parents=True)
    (tmp_path / 'src' / 'm.obj').write_text('o', encoding='utf-8')
    p = d / 'w.sdf'
    p.write_text(text, encoding='utf-8')
    return p


@pytest.mark.parametrize('sensors_xml,word', [
    ('', '정확히 하나'),
    (CAM.format(rate=15, topic=cw.TOPIC) * 2, '정확히 하나'),
    (CAM.format(rate=10, topic=cw.TOPIC), '15'),
    (CAM.format(rate=15, topic='/other'), '정확히 하나'),
    (CAM.replace('type="camera"', 'type="depth_camera"').format(rate=15, topic=cw.TOPIC),
     '정확히 하나'),
    ('<sensor name="c" type="camera"><topic>/camera/image_raw</topic></sensor>', 'update_rate'),
])
def test_ambiguous_or_unexpected_is_refused(tmp_path, sensors_xml, word):
    src = make(tmp_path, sdf(sensors_xml))
    with pytest.raises(cw.Refused, match=word):
        cw.build(src, tmp_path / 'out.sdf')
    assert not (tmp_path / 'out.sdf').exists()


def test_missing_relative_file_is_refused(tmp_path):
    src = make(tmp_path, sdf(CAM.format(rate=15, topic=cw.TOPIC), uri='../nothing.obj'))
    with pytest.raises(cw.Refused, match='파일이 없다'):
        cw.build(src, tmp_path / 'out.sdf')


def test_small_world_keeps_comment_and_other_uris(tmp_path):
    other = '<sensor name="lidar" type="gpu_lidar"><update_rate>15</update_rate></sensor>'
    text = sdf(CAM.format(rate=15, topic=cw.TOPIC) + other, uri='../m.obj')
    text = text.replace('</link>', '<visual name="f"><geometry><mesh><uri>model://x/y.dae'
                        '</uri></mesh></geometry></visual></link>')
    src = make(tmp_path, text)
    cw.build(src, tmp_path / 'o' / 'out.sdf')
    out = (tmp_path / 'o' / 'out.sdf').read_text(encoding='utf-8')
    assert '<!-- keep me -->' in out and 'model://x/y.dae' in out
    assert str((tmp_path / 'src' / 'm.obj').resolve()) in out
    assert out.count('<update_rate>20</update_rate>') == 1
    assert '<update_rate>15</update_rate></sensor>' in out    # lidar 그대로


def test_broken_xml_is_refused(tmp_path):
    src = make(tmp_path, sdf(CAM.format(rate=15, topic=cw.TOPIC)).replace('</world>', ''))
    with pytest.raises(cw.Refused, match='XML'):
        cw.build(src, tmp_path / 'out.sdf')
