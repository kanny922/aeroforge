import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import {
  OBSTACLE_VISUAL_LAYOUT,
  OBSTACLE_VISUAL_PARTS,
  containmentViolations,
  dimsOf,
  groupVisualParts,
  isPartInside,
  partAabb,
  type PartBatch,
} from './obstacle-visuals.js';

function countOf(batch: PartBatch): number {
  return OBSTACLE_VISUAL_PARTS.filter((part) => part.batch === batch).length;
}

/** 逐批输出「视觉包围盒 vs 所属 AABB」对比（取该批第一个实例） */
function envelopeTable(): void {
  console.log('  批（构件） | 视觉 [x,y,z] | 所属 AABB [x,y,z] | 实例数');
  for (const group of groupVisualParts()) {
    const part = group.parts[0]!;
    const owner = OBSTACLE_VISUAL_LAYOUT.flatMap((layout) => layout.aabbs).filter((box) => isPartInside(part, box))[0]!;
    console.log(
      `  ${group.batch.padEnd(11)} | ${dimsOf(partAabb(part)).map((v) => v.toFixed(3)).join(' × ')} | ${dimsOf(owner).map((v) => v.toFixed(3)).join(' × ')} | ${group.parts.length}`,
    );
  }
}

describe('障碍视觉构件：包围盒与数据来源', () => {
  it('验收：所有构件的视觉包围盒严格落在所属 AABB 内（相机射线求交同一套）', () => {
    const violations = containmentViolations();
    if (violations.length > 0) console.log(violations.join('\n'));
    assert.deepEqual(violations, []);
    assert.ok(OBSTACLE_VISUAL_PARTS.length > 0);
  });

  it('逐构件复核：每个构件至少被所属障碍的一个 AABB 完全包含', () => {
    for (const layout of OBSTACLE_VISUAL_LAYOUT) {
      for (const part of layout.parts) {
        assert.ok(layout.aabbs.some((box) => isPartInside(part, box)), `${layout.kind}/${part.batch} 越界`);
      }
    }
  });

  it('几何数据来源不动：AABB 尺寸锁定为 F450 场地原值', () => {
    assert.equal(dimsOf(OBSTACLE_VISUAL_LAYOUT[0]!.aabbs[0]!).join('×'), '2.4×1.2×2');
    assert.equal(dimsOf(OBSTACLE_VISUAL_LAYOUT[1]!.aabbs[0]!).join('×'), '1×1×6');
    assert.equal(dimsOf(OBSTACLE_VISUAL_LAYOUT[2]!.aabbs[0]!).join('×'), '4×0.6×0.6');
    const gate = OBSTACLE_VISUAL_LAYOUT[3]!;
    assert.equal(dimsOf(gate.aabbs[0]!).join('×'), '0.3×0.3×2.8');
    assert.equal(dimsOf(gate.aabbs[2]!).join('×'), '0.3×2.4×0.4');
  });

  it('pipe 为水平圆柱（轴向 NED x），不再是方梁', () => {
    const bodies = OBSTACLE_VISUAL_PARTS.filter((part) => part.batch === 'pipeBody');
    assert.equal(bodies.length, 2);
    for (const body of bodies) {
      assert.equal(body.shape, 'cylinder');
      assert.equal(body.axis, 'x');
      assert.ok(body.size.y === body.size.z, '圆柱横截面两轴应等径');
      assert.ok(body.size.x > body.size.y, '沿轴长度应大于直径（水平管）');
      assert.ok(body.size.y < 0.6 && body.size.x < 4.01, '直径与长度仍在 AABB 内');
    }
  });
});

describe('障碍视觉构件：合批与配色', () => {
  it('合批数量与构件计数符合建模说明', () => {
    assert.deepEqual(
      (
        [
          'shelfPost',
          'shelfBoard',
          'shelfCrate',
          'towerRib',
          'towerBand',
          'towerBeacon',
          'pipeBody',
          'pipeFlange',
          'pipeHoop',
          'gatePost',
          'gateLintel',
          'gateGlow',
        ] as const
      ).map(countOf),
      [8, 6, 10, 8, 24, 2, 2, 4, 6, 2, 1, 3],
    );
    const groups = groupVisualParts();
    assert.equal(groups.length, 12);
    assert.equal(groups.reduce((sum, group) => sum + group.parts.length, 0), OBSTACLE_VISUAL_PARTS.length);
  });

  it('纸箱同批内配色下标循环（不开额外 draw call）', () => {
    const crates = OBSTACLE_VISUAL_PARTS.filter((part) => part.batch === 'shelfCrate');
    assert.deepEqual(
      crates.map((crate) => crate.tint),
      [0, 1, 2, 0, 1, 0, 1, 2, 0, 1],
    );
  });

  it('打印视觉包围盒 vs AABB 对比表（验收用）', () => {
    envelopeTable();
  });
});
