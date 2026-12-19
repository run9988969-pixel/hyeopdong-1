"""문서 ↔ 구현 정합성 가드: 인터페이스 개수, 런치 인자, ros2 run 실행 파일 이름."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
README = (ROOT / 'README.md').read_text(encoding='utf-8')


def test_interface_count_matches_readme():
    base = ROOT / 'src' / 'hyeopdong_interfaces'
    n = sum(len(list((base / d).glob(f'*.{d}'))) for d in ('msg', 'srv', 'action'))
    m = re.search(r'= (\d+)종', README)
    assert m, 'README 디렉터리 구조에 "= N종" 표기가 있어야 함'
    assert int(m.group(1)) == n


def test_launch_args_documented():
    launch = (ROOT / 'src/block_control/launch/cell_bringup.launch.py').read_text(encoding='utf-8')
    args = re.findall(r"DeclareLaunchArgument\(\s*'([a-z_]+)'", launch)
    assert args
    missing = [a for a in args if f'| `{a}` |' not in README]
    assert not missing, f'README 런치 옵션 표에 없음: {missing}'


def test_ros2_run_executables_exist():
    entries = {}
    for setup in (ROOT / 'src').glob('*/setup.py'):
        entries[setup.parent.name] = set(re.findall(r"'([a-z_0-9]+) = ", setup.read_text(encoding='utf-8')))
    for pkg, exe in re.findall(r'ros2 run ([a-z_0-9]+) ([a-z_0-9]+)', README):
        assert exe in entries.get(pkg, set()), f'{pkg}/{exe} 가 setup.py console_scripts에 없음'
