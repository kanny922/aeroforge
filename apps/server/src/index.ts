/**
 * AeroForge PX4/QGC UDP 桥接服务入口。
 * 运行：node apps/server/dist/index.js --mode a|b --port 14550 --level mission/levels/square-01.json
 * 交互命令：arm / disarm / takeoff / land / reset / status / quit（每行一条）。
 */

import { createInterface } from 'node:readline';
import { loadLevelFile } from '@aeroforge/mission';
import { Px4Bridge } from './bridge.js';
import { parseServerArgs, resolveLevelPath, serverUsage } from './config.js';
import { SimulationSession } from './session.js';

function installCliCommands(session: SimulationSession, shutdown: () => Promise<void>): void {
  const cli = createInterface({ input: process.stdin, output: process.stdout, terminal: false });
  const help =
    '命令：arm | disarm | takeoff | land | reset | status | quit';
  cli.on('line', (line) => {
    const command = line.trim();
    switch (command) {
      case 'arm':
        console.log(session.arm() ? '已 ARM' : 'ARM 失败（炸机或已降落）');
        break;
      case 'disarm':
        session.disarm();
        console.log('已 DISARM，仿真冻结');
        break;
      case 'takeoff':
        console.log(session.takeoff() ? '起飞目标：3 m AGL' : 'TAKEOFF 失败（炸机或已降落）');
        break;
      case 'land':
        console.log(session.land() ? '开始降落' : 'LAND 失败（未 ARM 或已炸机）');
        break;
      case 'reset':
        session.reset();
        console.log('已复位：初始状态、DISARM');
        break;
      case 'status':
        console.log(JSON.stringify(session.status()));
        break;
      case 'quit':
      case 'exit':
        void shutdown();
        break;
      case 'help':
      case '':
        console.log(help);
        break;
      default:
        console.log(`未知命令 ${command}；${help}`);
        break;
    }
  });
}

async function main(): Promise<void> {
  const config = parseServerArgs(process.argv.slice(2));
  if (config === 'help') {
    console.log(serverUsage());
    return;
  }
  const levelPath = resolveLevelPath(config.levelPath);
  const level = loadLevelFile(levelPath);
  const session = new SimulationSession(level);
  const bridge = new Px4Bridge({ mode: config.mode, port: config.port, session });
  let closing = false;
  const shutdown = async (): Promise<void> => {
    if (closing) return;
    closing = true;
    await bridge.close();
    console.log('桥接服务已停止');
  };
  await bridge.start();
  console.log(`关卡：${level.id}（${levelPath}）`);
  console.log(`监听：0.0.0.0:${bridge.address()?.port ?? config.port}，仿真机 sysid=1 compid=1`);
  console.log('CLI 命令：arm / disarm / takeoff / land / reset / status / quit');
  process.once('SIGINT', () => void shutdown());
  process.once('SIGTERM', () => void shutdown());
  installCliCommands(session, shutdown);
}

main().catch((error: unknown) => {
  console.error(error instanceof Error ? error.message : String(error));
  process.exitCode = 1;
});