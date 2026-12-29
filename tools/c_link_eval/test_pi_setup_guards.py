"""
A 의 tools/pi_setup/pi_setup.sh 에 pi_setup_guards.patch 를 적용한 사본의 시험.

원본은 A 파트 파일이라 고치지 않는다. 패치는 C 제안이며 A 와 합의되지 않았다. 저장소 루트에서
사본을 만든다:  patch -p1 -o /tmp/pi_setup.sh < tools/c_link_eval/pi_setup_guards.patch
A 가 원본에 같은 수정을 넣으면 패치가 맞지 않아 실패한다. 그때 패치를 지우고 원본을 시험한다.

PATH 에 가짜 명령만 두고 HOME 도 임시 폴더로 바꿔 실행한다. 가짜 sudo 는 기록만 하고 실패하므로
스크립트가 잘못 진행해도 첫 sudo 에서 멈춘다. 5단계는 그 부분만 떼어 임시 폴더에서 돌린다.
설치·네트워크·장비 접근은 없다.
"""

from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
NAME = 'tools/pi_setup/pi_setup.sh'
PATCH = ROOT / 'tools/c_link_eval/pi_setup_guards.patch'
BASH = shutil.which('bash')
WANTED = '[connection]\nwifi.powersave = 2\n'


def stub(folder, name, body):
    path = folder / name
    path.write_text(f'#!{BASH}\n{body}\n')
    path.chmod(0o755)


@pytest.fixture
def script(tmp_path):
    """저장소 원본을 임시 폴더에 복사하고 패치를 적용한 사본."""
    copy = tmp_path / 'repo' / NAME
    copy.parent.mkdir(parents=True)
    shutil.copy(ROOT / NAME, copy)
    done = subprocess.run(['patch', '-p1', '--batch', '--forward', '--fuzz=0', '-i', PATCH],
                          cwd=tmp_path / 'repo', capture_output=True, text=True, timeout=20)
    assert done.returncode == 0, f'패치가 원본에 맞지 않음: {done.stdout}{done.stderr}'
    return copy


@pytest.fixture
def box(tmp_path):
    """(실행 함수, sudo 기록 파일). 진짜 명령은 PATH 에 하나도 없다."""
    fake, log = tmp_path / 'bin', tmp_path / 'sudo.log'
    fake.mkdir()
    stub(fake, 'id', 'echo 1000')
    stub(fake, 'uname', 'echo aarch64')
    stub(fake, 'sudo', f'echo "$*" >> "{log}"; exit 1')

    def run(*argv):
        return subprocess.run([BASH, *argv], capture_output=True, text=True, timeout=20,
                              cwd=tmp_path, stdin=subprocess.DEVNULL,
                              env={'PATH': str(fake), 'HOME': str(tmp_path), 'USER': 'pi'})
    return run, log


@pytest.mark.parametrize('args', [['--dry-run'], ['-h'], ['--no-powersave', 'x'], ['']])
def test_any_argument_is_refused_before_sudo(box, script, args):
    run, log = box
    done = run(str(script), *args)
    assert not log.exists(), 'sudo 까지 진행함'
    assert done.returncode != 0
    assert '지원하지 않' in done.stderr


def test_without_arguments_it_still_starts(box, script):
    run, log = box
    if 'VERSION_CODENAME=noble' not in Path('/etc/os-release').read_text():
        pytest.skip('스크립트가 Ubuntu 24.04 에서만 sudo 까지 간다')
    run(str(script))
    assert log.read_text() == '-v\n'       # 첫 sudo. 가짜라서 여기서 끝난다


@pytest.fixture
def step5(box, script, tmp_path):
    """5단계만 임시 /etc/NetworkManager 에서 돌린다. 가짜 sudo 는 tee 만 흉내 낸다."""
    run, _ = box
    text = script.read_text(encoding='utf-8')
    start = text.index('step "5 ')
    block = text[start:text.index('if [ "${PI_NO_AUTO_UPDATE', start)]
    etc = tmp_path / 'NetworkManager'
    assert '/etc/NetworkManager' in block
    (tmp_path / 'step5.sh').write_text(
        'set -euo pipefail\nstep() { echo "=== $*"; }\n'
        + block.replace('/etc/NetworkManager', str(etc)) + '\necho NEXT\n')
    stub(tmp_path / 'bin', 'sudo',
         '[ "$1" = tee ] || exit 1\nIFS= read -r -d "" text\nprintf %s "$text" > "$2"')

    def go(nmcli, folder):
        if nmcli:
            stub(tmp_path / 'bin', 'nmcli', 'exit 1')      # 부르지 않고 있는지만 본다
        if folder:
            (etc / 'conf.d').mkdir(parents=True, exist_ok=True)
        return run('step5.sh'), etc / 'conf.d/99-wifi-powersave-off.conf'
    return go


@pytest.mark.parametrize('nmcli,folder', [(False, False), (True, False), (False, True)])
def test_without_networkmanager_it_warns_and_goes_on(step5, nmcli, folder):
    done, conf = step5(nmcli, folder)
    assert done.returncode == 0 and done.stdout.endswith('NEXT\n'), done.stderr
    assert '경고' in done.stdout + done.stderr and not conf.exists()


def test_with_networkmanager_the_setting_is_written_once(step5):
    done, conf = step5(True, True)
    assert done.returncode == 0 and conf.read_text() == WANTED
    assert '경고' not in done.stdout + done.stderr
    conf.write_text('mine')
    done, conf = step5(True, True)
    assert '이미 있음' in done.stdout and conf.read_text() == 'mine'
