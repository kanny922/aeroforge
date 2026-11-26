/**
 * LLM 关卡生成离线演示：注入 mock transport 模拟 qwen-plus 的 submit_mission 工具调用。
 * 本机未配置 DASHSCOPE_API_KEY，因此不发起网络请求；三条指令分别覆盖：
 *   1) 正常巡检 → 一次通过校验；
 *   2) 刁钻指令 → 首次提交非法，回传完整字段路径后重试成功；
 *   3) 越界指令 → 模型声明 feasible=false，立即回退 square-01。
 * 用法：node packages/mission/scripts/llm-demo.mjs（需先 tsc -b packages/mission）
 */

import { generateLevel } from '../dist/index.js';

function toolResponse(payload) {
  return {
    choices: [{ message: { tool_calls: [
      { function: { name: 'submit_mission', arguments: JSON.stringify(payload) } },
    ] } }],
  };
}

const inspectionLevel = {
  id: 'llm-inspection',
  name: '厂区巡检',
  difficulty: 2,
  course: 'waypoints',
  durationSeconds: 40,
  drone: { mass: 1.5, batteryMah: 5000 },
  wind: { mean: [0, 0, 0], turbulenceSigma: 0.2 },
  obstacles: [{ kind: 'shelf', center: [0, 2] }],
  waypoints: [
    { p: [0, 0, -2] },
    { p: [3, 0, -2] },
    { p: [3, 3, -2], holdTime: 2, action: 'photo' },
    { p: [0, 3, -2] },
    { p: [0, 0, -2] },
  ],
  scoring: { weights: { time: 0.25, deviation: 0.25, energy: 0.2, collision: 0.3 } },
};

const gateLevel = {
  id: 'llm-gate',
  name: '两门穿越',
  difficulty: 3,
  course: 'gate',
  durationSeconds: 18,
  drone: { mass: 1.5, batteryMah: 5000 },
  wind: { mean: [0, 0, 0], turbulenceSigma: 0.1 },
  obstacles: [
    { kind: 'ringGate', center: [4, 0] },
    { kind: 'ringGate', center: [7, 0] },
  ],
  scoring: { weights: { time: 0.4, deviation: 0.3, collision: 0.3 } },
};

const retryHints = [];

async function runNormal() {
  const generated = await generateLevel('在厂区飞一圈巡检，两个拍照点各停 2 秒', {
    apiKey: 'demo-mock',
    transport: async () => toolResponse({ feasible: true, level: inspectionLevel }),
  });
  return generated;
}

async function runTricky() {
  let call = 0;
  return generateLevel('穿两道门，但航线必须从门框外侧包抄', {
    apiKey: 'demo-mock',
    transport: async (request) => {
      call++;
      if (call === 1) {
        const broken = { ...gateLevel, difficulty: 9, durationSeconds: -3 };
        broken.wind = { mean: [0, 'sideways', 0], turbulenceSigma: 0.1 };
        return toolResponse({ feasible: true, level: broken });
      }
      const messages = request.body.messages;
      retryHints.push(messages[messages.length - 1].content);
      return toolResponse({ feasible: true, level: gateLevel });
    },
  });
}

async function runOutOfScope() {
  return generateLevel('去月球环形山巡检，顺便拍地球', {
    apiKey: 'demo-mock',
    transport: async () => toolResponse({ feasible: false, reason: '月球超出低空平台 30 m / 8 m 高度包线' }),
  });
}

function report(title, prompt, generated) {
  console.log(`\n=== ${title} ===`);
  console.log(`指令：${prompt}`);
  console.log(`模型轮数：${generated.attempts}　回退：${generated.fallbackUsed ? '是' : '否'}`);
  console.log(`关卡：${generated.level.id}（${generated.level.name}，course=${generated.level.course}，难度 ${generated.level.difficulty}）`);
  console.log(`说明：${generated.notice}`);
  if (generated.level.waypoints) {
    console.log(`航点：${generated.level.waypoints.map((w) => `[${w.p.join(',')}]${w.holdTime ? ` hold ${w.holdTime}s` : ''}`).join(' → ')}`);
  }
}

const normal = await runNormal();
report('指令 1｜正常巡检', '在厂区飞一圈巡检，两个拍照点各停 2 秒', normal);

const tricky = await runTricky();
report('指令 2｜刁钻指令', '穿两道门，但航线必须从门框外侧包抄', tricky);
console.log('重试时回传的纠错提示：');
console.log(retryHints[0]);

const outOfScope = await runOutOfScope();
report('指令 3｜越界指令', '去月球环形山巡检，顺便拍地球', outOfScope);
console.log('\n注：以上为 mock transport 演示；配置 DASHSCOPE_API_KEY 后同一入口会走真实 qwen-plus。');