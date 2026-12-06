#!/usr/bin/env python3
"""ODM 지형 메시를 충돌용으로 단순화하고, generated_world.sdf 의 충돌 메시만 교체한다.

보이는 지형(visual)은 원본 고해상도 메시 그대로 두고,
물리 엔진이 계산하는 충돌(collision) 메시만 가벼운 버전으로 바꾼다.

사용법:
  python3 simplify_collision.py <generated_world.sdf> [--faces 20000]
"""
import argparse
import re
import shutil
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world', help='generated_world.sdf 경로')
    ap.add_argument('--faces', type=int, default=20000, help='충돌 메시 목표 삼각형 수')
    args = ap.parse_args()

    world = Path(args.world).expanduser().resolve()
    sdf = world.read_text(encoding='utf-8')

    m = re.search(r'(<collision name="terrain_collision">.*?<uri>)file://([^<]+)(</uri>)', sdf, re.S)
    if not m:
        raise SystemExit('terrain_collision 블록을 찾지 못했습니다. make world 로 만든 월드인지 확인하세요.')
    src = Path(m.group(2))
    if src.name.endswith('_collision.obj'):
        raise SystemExit(f'이미 단순화된 충돌 메시를 쓰고 있습니다: {src}\n'
                         f'다시 하려면 {world}.bak 으로 되돌린 뒤 실행하세요.')

    print(f'원본 메시 읽는 중: {src}')
    mesh = trimesh.load(src, force='mesh', process=False, skip_materials=True)
    mesh.merge_vertices()
    v = np.asarray(mesh.vertices, dtype=np.float32)
    f = np.asarray(mesh.faces, dtype=np.int64)
    print(f'  원본 삼각형 수: {len(f):,}')

    if len(f) > args.faces:
        v2, f2 = fast_simplification.simplify(v, f, target_reduction=1.0 - args.faces / len(f))
    else:
        v2, f2 = v, f
    print(f'  단순화 후 삼각형 수: {len(f2):,}')

    out = world.parent / 'terrain_collision.obj'
    # Gazebo(DART)는 법선(vn)이 없는 메시를 무시하고 크래시하므로 법선을 함께 저장
    n = trimesh.Trimesh(v2, f2, process=False).vertex_normals
    with open(out, 'w') as o:
        o.write('o terrain_collision\n')
        o.writelines(f'v {a:.6f} {b:.6f} {c:.6f}\n' for a, b, c in v2)
        o.writelines(f'vn {a:.6f} {b:.6f} {c:.6f}\n' for a, b, c in n)
        o.writelines(f'f {a}//{a} {b}//{b} {c}//{c}\n' for a, b, c in (np.asarray(f2) + 1))
    print(f'충돌 메시 저장: {out}')

    shutil.copy2(world, str(world) + '.bak')
    sdf = sdf[:m.start()] + m.group(1) + 'file://' + str(out) + m.group(3) + sdf[m.end():]
    world.write_text(sdf, encoding='utf-8')
    print(f'월드 수정 완료 (원본 백업: {world}.bak)')


if __name__ == '__main__':
    main()
