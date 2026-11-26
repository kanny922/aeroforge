/**
 * LLM 关卡生成：自然语言 → LevelSpec（DashScope OpenAI 兼容接口，模型 qwen-plus）。
 * 物理含义：模型被强制调用 submit_mission 工具，参数经 schema.ts 全路径校验；
 * 校验失败把完整错误路径回传重试（最多 2 次），仍失败则回退内置 square-01 并给出显式提示。
 * 越界请求（如「去月球巡检」）由模型返回 feasible=false + reason，同样走回退，绝不生成空关卡。
 * 安全：API Key 只从环境变量 DASHSCOPE_API_KEY 读取，禁止硬编码；
 * 无 Key 时不发请求，直接回退并提示（便于离线环境复现）。
 * 参考：DashScope compatible-mode /v1/chat/completions；docs/spec.md §11。
 */

import { parseLevelSpec } from './schema.js';
import { fallbackLevel } from './levels.js';
import type { LevelSpec } from './types.js';

const DEFAULT_BASE_URL = 'https://dashscope.aliyuncs.com/compatible-mode/v1';
const DEFAULT_MODEL = 'qwen-plus';
const TOOL_NAME = 'submit_mission';
/** 校验失败后的重试次数（总尝试 = 1 + maxRetries） */
const DEFAULT_MAX_RETRIES = 2;

export interface LlmTransportRequest {
  readonly url: string;
  readonly apiKey: string;
  readonly body: unknown;
}

/** 可注入传输层（测试/离线演示用 mock；默认 fetch） */
export type LlmTransport = (request: LlmTransportRequest) => Promise<unknown>;

export interface GenerateLevelOptions {
  readonly transport?: LlmTransport;
  readonly apiKey?: string;
  readonly model?: string;
  readonly baseUrl?: string;
  readonly maxRetries?: number;
}

export interface GeneratedLevel {
  readonly level: LevelSpec;
  /** true 表示使用了兜底关卡（square-01） */
  readonly fallbackUsed: boolean;
  /** 面向用户/日志的说明（回退原因或校验重试信息） */
  readonly notice: string;
  /** 实际调用模型的轮数（无 Key 为 0） */
  readonly attempts: number;
}

export class LevelGenerationError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'LevelGenerationError';
  }
}

/** 模型的工具参数：feasible=false 时只需 reason；feasible=true 时 level 必须是完整 LevelSpec */
export function missionToolSchema(): Record<string, unknown> {
  const vec3 = { type: 'array', items: { type: 'number' }, minItems: 3, maxItems: 3 };
  const obstacle = {
    type: 'object',
    properties: {
      kind: { type: 'string', enum: ['shelf', 'tower', 'ringGate', 'pipe'] },
      center: { type: 'array', items: { type: 'number' }, minItems: 2, maxItems: 2 },
      size: vec3,
    },
    required: ['kind', 'center'],
  };
  const waypoint = {
    type: 'object',
    properties: {
      p: vec3,
      yaw: { type: 'number' },
      holdTime: { type: 'number' },
      action: { type: 'string' },
    },
    required: ['p'],
  };
  const weights = {
    type: 'object',
    properties: {
      time: { type: 'number' },
      deviation: { type: 'number' },
      energy: { type: 'number' },
      collision: { type: 'number' },
      smooth: { type: 'number' },
    },
  };
  const level = {
    type: 'object',
    properties: {
      id: { type: 'string' },
      name: { type: 'string' },
      difficulty: { type: 'integer', minimum: 1, maximum: 5 },
      course: { type: 'string', enum: ['hover', 'square', 'gate', 'waypoints'] },
      durationSeconds: { type: 'number' },
      drone: {
        type: 'object',
        properties: { mass: { type: 'number' }, batteryMah: { type: 'number' } },
      },
      wind: {
        type: 'object',
        properties: {
          mean: vec3,
          turbulenceSigma: { type: 'number' },
          gusts: {
            type: 'array',
            maxItems: 1,
            items: {
              type: 'object',
              properties: {
                t0: { type: 'number' },
                duration: { type: 'number' },
                amplitude: { type: 'number' },
                direction: vec3,
              },
              required: ['t0', 'duration', 'amplitude', 'direction'],
            },
          },
        },
        required: ['mean', 'turbulenceSigma'],
      },
      obstacles: { type: 'array', items: obstacle },
      waypoints: { type: 'array', items: waypoint },
      formation: {
        type: 'object',
        properties: { count: { type: 'integer', minimum: 1, maximum: 10 }, spacing: { type: 'number' } },
        required: ['count', 'spacing'],
      },
      scoring: {
        type: 'object',
        properties: { weights, energyBudgetMah: { type: 'number' } },
        required: ['weights'],
      },
    },
    required: ['id', 'name', 'difficulty', 'course', 'durationSeconds', 'drone', 'wind', 'obstacles', 'scoring'],
  };
  return {
    type: 'object',
    properties: {
      feasible: { type: 'boolean' },
      reason: { type: 'string' },
      level,
    },
    required: ['feasible'],
  };
}

const SYSTEM_PROMPT = `你是无人机算法验证平台「翼境 AeroForge」的关卡设计器。
把用户的中文需求转成 LevelSpec，并强制调用 submit_mission 工具提交。

硬约束：
- 坐标系 NED：地面 z=0，向上为负 z；单位 SI（m、s、m/s、rad）。
- course 只能是 hover / square / gate / waypoints。
- course=waypoints 时 waypoints 至少 2 个；holdTime 表示到达后悬停拍照秒数。
- 风场只有稳态风 mean + 湍流 turbulenceSigma + 至多 1 条阵风 gusts。
- 障碍 kind 只能是 shelf / tower / ringGate / pipe；center 为 [x,y]。
- 所有航点与障碍必须落在 |x|,|y| ≤ 30 m、高度 0.5–8 m 的室内/低空范围。
- scoring.weights 至少给 time/deviation/energy/collision/smooth 中一项，取值 0–1。

如果用户请求与四旋翼低空飞行无关、物理上不可行或超出平台范围（例如去月球、星际旅行），
不要编造关卡：返回 feasible=false 并在 reason 中说明原因。否则 feasible=true 并给出完整 level。`;

interface ToolCallMessage {
  readonly choices?: readonly {
    readonly message?: {
      readonly tool_calls?: readonly { readonly function?: { readonly name?: string; readonly arguments?: string } }[];
    };
  }[];
}

/** 解析工具调用参数文本为 { feasible, reason, level } */
function extractToolArguments(response: unknown): { feasible: boolean; reason?: string; level?: unknown } {
  const message = (response as ToolCallMessage)?.choices?.[0]?.message;
  const call = message?.tool_calls?.find((item) => item.function?.name === TOOL_NAME) ?? message?.tool_calls?.[0];
  const raw = call?.function?.arguments;
  if (typeof raw !== 'string' || raw.length === 0) {
    throw new LevelGenerationError('模型未返回 submit_mission 工具调用');
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(raw);
  } catch {
    throw new LevelGenerationError(`工具参数不是合法 JSON：${raw.slice(0, 200)}`);
  }
  const record = parsed as { feasible?: unknown; reason?: unknown; level?: unknown };
  return {
    feasible: record.feasible !== false,
    ...(typeof record.reason === 'string' ? { reason: record.reason } : {}),
    ...(record.level !== undefined ? { level: record.level } : {}),
  };
}

async function defaultTransport(request: LlmTransportRequest): Promise<unknown> {
  const response = await fetch(request.url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json', Authorization: `Bearer ${request.apiKey}` },
    body: JSON.stringify(request.body),
  });
  if (!response.ok) {
    const text = await response.text();
    throw new LevelGenerationError(`DashScope HTTP ${response.status}：${text.slice(0, 300)}`);
  }
  return response.json();
}

function requestBody(model: string, userPrompt: string, retryHint?: string): unknown {
  const messages = [
    { role: 'system', content: SYSTEM_PROMPT },
    { role: 'user', content: userPrompt },
    ...(retryHint ? [{ role: 'user', content: retryHint }] : []),
  ];
  return {
    model,
    messages,
    tools: [
      {
        type: 'function',
        function: {
          name: TOOL_NAME,
          description: '提交关卡规格（LevelSpec）或声明请求不可行',
          parameters: missionToolSchema(),
        },
      },
    ],
    tool_choice: { type: 'function', function: { name: TOOL_NAME } },
  };
}

/**
 * 自然语言 → 关卡。
 * 无 Key 且未注入 transport：不发请求，回退 square-01 并提示（离线可复现）。
 */
export async function generateLevel(prompt: string, options: GenerateLevelOptions = {}): Promise<GeneratedLevel> {
  if (prompt.trim().length === 0) throw new LevelGenerationError('需求描述为空');
  const apiKey = options.apiKey ?? process.env.DASHSCOPE_API_KEY;
  const transport = options.transport;
  if (!transport && !apiKey) {
    const level = fallbackLevel();
    return {
      level,
      fallbackUsed: true,
      notice: '未配置 DASHSCOPE_API_KEY（或注入 transport），未调用模型，已回退内置 square-01',
      attempts: 0,
    };
  }
  const send = transport ?? defaultTransport;
  const url = `${(options.baseUrl ?? DEFAULT_BASE_URL).replace(/\/$/, '')}/chat/completions`;
  const model = options.model ?? DEFAULT_MODEL;
  const maxRetries = options.maxRetries ?? DEFAULT_MAX_RETRIES;
  let lastError = '未知错误';
  for (let attempt = 0; attempt <= maxRetries; attempt++) {
    const retryHint =
      attempt === 0
        ? undefined
        : `上一次提交未通过校验（第 ${attempt} 次重试）：\n${lastError}\n请修正后重新调用 ${TOOL_NAME}。`;
    let response: unknown;
    try {
      response = await send({ url, apiKey: apiKey ?? '', body: requestBody(model, prompt, retryHint) });
    } catch (error) {
      lastError = (error as Error).message;
      continue;
    }
    try {
      const { feasible, reason, level } = extractToolArguments(response);
      if (!feasible) {
        return {
          level: fallbackLevel(),
          fallbackUsed: true,
          notice: `模型判定请求不可行：${reason ?? '未给出原因'}；已回退内置 square-01`,
          attempts: attempt + 1,
        };
      }
      if (level === undefined) throw new LevelGenerationError('模型返回 feasible=true 但缺少 level');
      const spec = parseLevelSpec(level);
      return {
        level: spec,
        fallbackUsed: false,
        notice: attempt === 0 ? '模型一次通过校验' : `模型第 ${attempt + 1} 次提交通过校验`,
        attempts: attempt + 1,
      };
    } catch (error) {
      lastError = (error as Error).message;
    }
  }
  const level = fallbackLevel();
  return {
    level,
    fallbackUsed: true,
    notice: `生成失败（尝试 ${maxRetries + 1} 次），已回退内置 square-01。最后错误：${lastError}`,
    attempts: maxRetries + 1,
  };
}