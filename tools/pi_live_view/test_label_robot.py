from label_robot import draw_labels, FONT, nearest
from pathlib import Path
from PIL import Image
import pytest


def test_nearest():
    frames = {1798615149.1602747: 'a', 1798615149.1936: 'b'}
    assert nearest(frames, 1798615149.160275) == 'a'
    assert nearest(frames, 1798615149.177) is None
    assert nearest({}, 1.0) is None


@pytest.mark.skipif(not Path(FONT).exists(), reason='글꼴 없음')
def test_label_sits_on_head_and_stays_inside():
    image = Image.new('RGB', (640, 480))
    draw_labels(image, [(300, 100, 100, 300), (600, 0, 40, 200)])
    assert image.getpixel((350, 71)) == (215, 25, 25)       # 박스 위쪽 가운데
    assert image.getpixel((638, 1)) == (215, 25, 25)        # 화면 끝에서도 안 잘림
    assert image.getpixel((350, 300)) == (0, 0, 0)
