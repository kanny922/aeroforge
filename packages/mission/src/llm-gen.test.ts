/**
 * LLM 关卡生成测试（注入 mock transport，不发网络请求）：
 * 一次通过、校验失败重试、重试耗尽回退 square-01、越界请求回退、无 Key 回退。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { generateLevel, LevelGenerationError, type LlmTransportRequest } from './llm-gen.js';

function toolResponse(argumentsValue: unknown): unknown {
  return {
    choices: [
      {
        message: {
          tool_calls: [
            { function: { name: 'submit_mission', arguments: JSON.stringify(argumentsValue) } },
          ],
        },
      },
    ],
  };
}

function validGateLevel(): Record<string, unknown> {
  return {
    id: 'llm-gate',
    name: 'LLM 穿门',
    difficulty: 3,
    course: 'gate',
    durationSeconds: 15,
    drone: { mass: 1.5, batteryMah: 5000 },
    wind: { mean: [0, 0, 0], turbulenceSigma: 0 },
    obstacles: [
      { kind: 'ringGate', center: [4, 0] },
      { kind: 'ringGate', center: [7, 0] },
    ],
    scoring: { weights: { time: 0.4, deviation: 0.3, collision: 0.3 } },
  };
}

test('llm：mock 一次返回合法关卡 → 不回退，且请求强制工具调用', async () => {
  const requests: LlmTransportRequest[] = [];
  const generated = await generateLevel('在仓库里穿两个门', {
    apiKey: 'test-key',
    transport: async (request) => {
      requests.push(request);
      return toolResponse({ feasible: true, level: validGateLevel() });
    },
  });
  assert.equal(generated.fallbackUsed, false);
  assert.equal(generated.attempts, 1);
  assert.equal(generated.level.id, 'llm-gate');
  assert.equal(requests.length, 1);
  assert.ok(requests[0]!.url.endsWith('/chat/completions'));
  assert.equal(requests[0]!.apiKey, 'test-key');
  const body = requests[0]!.body as {
    model: string;
    tool_choice: { function: { name: string } };
    tools: readonly { function: { name: string } }[];
  };
  assert.equal(body.model, 'qwen-plus');
  assert.equal(body.tool_choice.function.name, 'submit_mission');
  assert.equal(body.tools[0]!.function.name, 'submit_mission');
});

test('llm：首次校验失败（带完整路径）→ 重试一次成功', async () => {
  const seenMessages: string[] = [];
  let call = 0;
  const generated = await generateLevel('方形航线加一个货架', {
    apiKey: 'test-key',
    transport: async (request) => {
      call++;
      const body = request.body as { messages: readonly { content: string }[] };
      seenMessages.push(body.messages[body.messages.length - 1]!.content);
      if (call === 1) {
        const bad = validGateLevel();
        bad.difficulty = 9;
        bad.wind = { mean: [0, 'x', 0], turbulenceSigma: 0 };
        return toolResponse({ feasible: true, level: bad });
      }
      return toolResponse({ feasible: true, level: validGateLevel() });
    },
  });
  assert.equal(generated.fallbackUsed, false);
  assert.equal(generated.attempts, 2);
  assert.ok(generated.notice.includes('第 2 次'), generated.notice);
  assert.ok(seenMessages[1]!.includes('difficulty: 超过上限'), seenMessages[1]!);
  assert.ok(seenMessages[1]!.includes('wind.mean[1]'), seenMessages[1]!);
});

test('llm：重试耗尽 → 回退 square-01 并带显式提示', async () => {
  let call = 0;
  const generated = await generateLevel('随便飞飞', {
    apiKey: 'test-key',
    transport: async () => {
      call++;
      return toolResponse({ feasible: true, level: { id: 'broken' } });
    },
  });
  assert.equal(call, 3);
  assert.equal(generated.fallbackUsed, true);
  assert.equal(generated.level.id, 'square-01');
  assert.equal(generated.attempts, 3);
  assert.ok(generated.notice.includes('回退'), generated.notice);
  assert.ok(generated.notice.includes('最后错误'), generated.notice);
});

test('llm：越界请求（feasible=false）→ 回退并转述原因，不生成空关卡', async () => {
  const generated = await generateLevel('去月球巡检', {
    apiKey: 'test-key',
    transport: async () => toolResponse({ feasible: false, reason: '月球超出低空飞行范围' }),
  });
  assert.equal(generated.fallbackUsed, true);
  assert.equal(generated.level.id, 'square-01');
  assert.ok(generated.notice.includes('月球'), generated.notice);
});

test('llm：无 Key 且无 transport → 不发请求，直接回退并提示', async () => {
  const saved = process.env.DASHSCOPE_API_KEY;
  delete process.env.DASHSCOPE_API_KEY;
  try {
    const generated = await generateLevel('悬停 10 秒');
    assert.equal(generated.fallbackUsed, true);
    assert.equal(generated.attempts, 0);
    assert.equal(generated.level.id, 'square-01');
    assert.ok(generated.notice.includes('DASHSCOPE_API_KEY'), generated.notice);
  } finally {
    if (saved !== undefined) process.env.DASHSCOPE_API_KEY = saved;
  }
});

test('llm：空需求抛错', async () => {
  await assert.rejects(generateLevel('   ', { apiKey: 'x' }), LevelGenerationError);
});