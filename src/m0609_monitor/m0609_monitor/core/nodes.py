"""ROS 노드가 켜지고 꺼지는 것을 지켜본다.

디스커버리 서버에 연결돼 있으면 다른 PC에서 실행한 노드도 보인다. 노드 이름은 코드 안에서
정하므로 파일 이름과 다를 수 있다. 같은 PC에서 방금 실행한 프로그램은 프로세스 목록에서
이름을 찾아 함께 적는다 (추정).
"""
import fnmatch
import os
import time

SETTLE_SEC = 6.0        # 처음 몇 초는 디스커버리가 덜 끝났으므로 '켜짐'으로 적지 않는다
GONE_SCANS = 2          # 연속으로 이만큼 안 보여야 '꺼짐' (잠깐 안 보이는 것은 무시)
LOCAL_SEC = 30.0        # 노드가 보이기 이 시간(초) 안에 시작한 프로세스만 찾는다
HIDDEN = ('launch_ros_*', 'transform_listener_impl_*')     # 잠깐 생기는 노드


def visible(name, own):
    base = name.rsplit('/', 1)[-1]
    return name != own and not base.startswith('_') and not any(fnmatch.fnmatch(base, p) for p in HIDDEN)


def is_system(name, patterns):
    return any(fnmatch.fnmatch(name, p) for p in patterns)


class NodeWatcher:
    def __init__(self, own='', local=True):
        self.own, self.local = own, local
        self.seen, self.missing = set(), {}
        self.t0, self.ready = time.monotonic(), False
        self._told = set()          # 이미 적은 프로세스 번호

    def update(self, names, now=None):
        """names: 지금 보이는 노드의 전체 이름. → (지금 노드 목록, 남길 문장 목록)"""
        now = time.monotonic() if now is None else now
        names = {n for n in names if visible(n, self.own)}
        if not self.ready:
            self.seen |= names
            if now - self.t0 < SETTLE_SEC:
                return sorted(self.seen), []
            self.ready = True
            self.seen = names
            if self.local:
                self._told |= {pid for pid, _ in local_programs()}     # 이미 돌던 것은 '방금 실행'이 아니다
            return sorted(names), ['실행 중: ' + (', '.join(sorted(names)) or '없음')]
        texts = []
        added = sorted(names - self.seen)
        for n in names:
            self.missing.pop(n, None)
        gone = []
        for n in self.seen - names:
            self.missing[n] = self.missing.get(n, 0) + 1
            if self.missing[n] >= GONE_SCANS:
                gone.append(n)
        for n in gone:
            self.missing.pop(n)
        self.seen = (self.seen | names) - set(gone)
        if added:
            text = '켜짐: ' + ', '.join(added)
            if self.local:
                progs = [(p, l) for p, l in local_programs() if p not in self._told]
                self._told |= {p for p, _ in progs}
                labels = dedupe([l for _, l in progs])
                if labels:
                    text += '  (이 PC에서 실행: ' + ', '.join(labels) + ')'
            texts.append(text)
        if gone:
            texts.append('꺼짐: ' + ', '.join(sorted(gone)))
        return sorted(self.seen), texts


def label(argv):
    """프로세스 명령줄 → 사람이 알아볼 이름. ROS 프로그램이 아니면 None"""
    a = [x for x in argv if x]
    if not a:
        return None
    line = ' '.join(a)
    if any(k in line for k in ('m0609_monitor', '_ros2_daemon', 'ros2cli')):
        return None
    for i, x in enumerate(a[:3]):
        if os.path.basename(x) == 'ros2' and i + 1 < len(a) and a[i + 1] in ('run', 'launch'):
            return ' '.join(['ros2', *a[i + 1:i + 4]])
    if os.path.basename(a[0]).startswith('python'):
        for x in a[1:]:
            if x.startswith('-'):
                continue
            if x.endswith('.py'):
                return os.path.basename(x)
            parts = x.split('/')
            if len(parts) >= 3 and parts[-3] == 'lib':
                return f'{parts[-2]}/{parts[-1]}'
            break
    return None


def dedupe(labels):
    """'ros2 run pkg exe'가 있으면 그 자식 프로세스 'pkg/exe'는 뺀다"""
    runs = {' '.join(l.split()[2:4]) for l in labels if l.startswith('ros2 run ')}
    out = []
    for l in labels:
        if l not in out and l.replace('/', ' ', 1) not in runs:
            out.append(l)
    return out


def local_programs(since=LOCAL_SEC):
    """→ [(pid, 이름)] 이 PC에서 since초 안에 시작한 내 ROS 프로그램"""
    out = []
    try:
        btime = next(int(l.split()[1]) for l in open('/proc/stat') if l.startswith('btime'))
        hz, uid, now, me = os.sysconf('SC_CLK_TCK'), os.getuid(), time.time(), os.getpid()
        pids = [int(p) for p in os.listdir('/proc') if p.isdigit()]
    except (OSError, StopIteration, ValueError):
        return out
    for pid in pids:
        if pid == me:
            continue
        try:
            if os.stat(f'/proc/{pid}').st_uid != uid:
                continue
            with open(f'/proc/{pid}/stat') as f:
                start = btime + int(f.read().rsplit(')', 1)[1].split()[19]) / hz
            if now - start > since:
                continue
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                name = label(f.read().decode('utf-8', 'replace').split('\0'))
        except (OSError, IndexError, ValueError):
            continue
        if name:
            out.append((pid, name))
    return out
