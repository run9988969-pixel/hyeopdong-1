#!/usr/bin/env python3
"""도면(CSV)을 검사하고 블록을 놓는 순서를 계산한다. 로봇은 움직이지 않는다.

  python3 planner.py 도면/3_속빈집.csv      → 도면/3_속빈집_순서.csv

도면 열: type, x, y, layer, rot
  x, y   블록이 차지하는 돌기 중 가장 작은 번호 (0~23)
  rot    0이면 2x3의 긴 쪽이 y방향, 90이면 x방향
순서 열
  grip           손가락이 닿는 면. x면 블록의 x방향 양옆, y면 y방향 양옆
  center_i/j     블록 중심. 2x2가 (0,0) 모서리에 있을 때를 0으로 한 칸 수
  height_mm      1층 블록보다 높은 정도
"""
import csv
import sys

PLATE, LAYER_MM = 24, 19.0
FINGER = 2              # 손가락에 필요한 블록 옆 빈칸 수 [가정: 손가락을 재서 확인할 것]
MIN_SUPPORT = 0.5       # 아래층 돌기와 맞물려야 하는 최소 비율 [가정]
SIZES = {'2x2': (2, 2), '2x3': (2, 3)}


class PlanError(Exception):
    pass


class Block:
    def __init__(self, n, type, x, y, layer, rot):
        if type not in SIZES:
            raise PlanError(f'{n}번째 줄: 모르는 블록 {type}')
        if int(rot) not in (0, 90):
            raise PlanError(f'{n}번째 줄: rot은 0 또는 90이어야 합니다')
        self.n, self.type, self.x, self.y, self.layer, self.rot = n, type, int(x), int(y), int(layer), int(rot)
        w, d = SIZES[type]
        self.w, self.d = (d, w) if self.rot else (w, d)
        self.cells = {(i, j) for i in range(self.x, self.x + self.w) for j in range(self.y, self.y + self.d)}

    def __str__(self):
        return f'{self.n}번째 줄 ({self.type}, x={self.x}, y={self.y}, {self.layer}층)'

    def finger_cells(self, axis):
        """그 방향으로 잡을 때 손가락이 들어갈 칸. 손가락 폭은 안전하게 면 전체로 본다."""
        xs, ys = range(self.x, self.x + self.w), range(self.y, self.y + self.d)
        if axis == 'x':
            return {(i, j) for j in ys for k in range(1, FINGER + 1) for i in (self.x - k, self.x + self.w - 1 + k)}
        return {(i, j) for i in xs for k in range(1, FINGER + 1) for j in (self.y - k, self.y + self.d - 1 + k)}

    def face(self, axis):
        """잡는 면의 종류: 긴 면 long, 짧은 면 short, 정사각형 any"""
        if self.w == self.d:
            return 'any'
        return 'long' if (self.d if axis == 'x' else self.w) == 3 else 'short'


def load(path):
    with open(path, encoding='utf-8-sig') as f:
        return [Block(n, **{k: r[k] for k in ('type', 'x', 'y', 'layer', 'rot')}) for n, r in enumerate(csv.DictReader(f), 1)]


def check(blocks):
    if not blocks:
        raise PlanError('블록이 없습니다')
    layers = {}
    for b in blocks:
        if b.layer < 1 or not all(0 <= v < PLATE for c in b.cells for v in c):
            raise PlanError(f'{b}: 조립판 밖입니다')
        used = layers.setdefault(b.layer, {})
        for c in b.cells:
            if c in used:
                raise PlanError(f'{b}: {used[c]}와 겹칩니다')
            used[c] = b
    for b in blocks:
        if b.layer > 1:
            on = len(b.cells & set(layers.get(b.layer - 1, ())))
            if on < len(b.cells) * MIN_SUPPORT:
                raise PlanError(f'{b}: 아래층 돌기에 {on}/{len(b.cells)}개만 걸립니다')


def order(blocks, faces):
    """완성 모양에서 거꾸로 하나씩 빼 보고 뒤집는다. 막히면 막힌 블록을 알려 준다.

    블록을 빼면 빈칸이 늘기만 하므로, 순서가 있으면 이 방법으로 반드시 찾는다.
    """
    result = []
    for layer in sorted({b.layer for b in blocks}):
        rest, out = sorted((b for b in blocks if b.layer == layer), key=lambda b: (b.y, b.x)), []
        while rest:
            for b in reversed(rest):
                taken = {c for o in rest if o is not b for c in o.cells}
                axis = next((a for a in 'xy' if b.face(a) in faces and not b.finger_cells(a) & taken), None)
                if axis:
                    rest.remove(b)
                    out.append((b, axis))
                    break
            else:
                raise PlanError('손가락이 들어갈 자리가 없습니다: ' + ', '.join(map(str, rest)))
        result += out[::-1]
    return result


def plan(blocks):
    """2x3은 잡는 면을 하나로 통일할 수 있으면 통일한다 (공급할 때 놓는 방향이 같아진다)"""
    check(blocks)
    for faces in ({'any', 'long'}, {'any', 'short'}):
        try:
            return order(blocks, faces)
        except PlanError:
            pass
    return order(blocks, {'any', 'long', 'short'})


def verify(steps):
    """계산한 순서대로 다시 놓아 보며 확인한다"""
    placed = []
    for b, axis in steps:
        if placed and b.layer < placed[-1].layer:
            raise PlanError(f'{b}: 층 순서가 틀립니다')
        hit = {c for o in placed if o.layer == b.layer for c in o.cells} & (b.finger_cells(axis) | b.cells)
        if hit:
            raise PlanError(f'{b}: 손가락이 부딪힙니다 {hit}')
        placed.append(b)


def save(steps, path):
    with open(path, 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f)
        w.writerow(['step', 'type', 'x', 'y', 'layer', 'rot', 'grip', 'grip_face', 'center_i', 'center_j', 'height_mm'])
        for n, (b, a) in enumerate(steps, 1):
            w.writerow([n, b.type, b.x, b.y, b.layer, b.rot, a, b.face(a), b.x + (b.w - 2) / 2, b.y + (b.d - 2) / 2, (b.layer - 1) * LAYER_MM])


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for path in sys.argv[1:]:
        try:
            steps = plan(load(path))
            verify(steps)
        except PlanError as e:
            sys.exit(f'{path}\n  만들 수 없음: {e}')
        out = path[:-4] + '_순서.csv'
        save(steps, out)
        kinds = {t: sum(b.type == t for b, _ in steps) for t in SIZES}
        faces = {b.face(a) for b, a in steps} - {'any'}
        print(f'{path}: 블록 {len(steps)}개 {kinds}, {max(b.layer for b, _ in steps)}층, 2x3 잡는 면 {faces or "-"} → {out}')


if __name__ == '__main__':
    main()
