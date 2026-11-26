import { useEffect, useState, type RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';

interface TimelineView {
  readonly start: number;
  readonly end: number;
  readonly time: number;
}

/** 10Hz 读取回放窗口；拖动只选历史快照，不修改物理 Worker 状态 */
export function Timeline({ runtimeRef, seek, resumeLive }: {
  readonly runtimeRef: RefObject<SimulationRuntime | null>;
  readonly seek: (time: number) => void;
  readonly resumeLive: () => void;
}) {
  const paused = useSimulationStore((state) => state.paused);
  const setPaused = useSimulationStore((state) => state.setPaused);
  const replayTime = useSimulationStore((state) => state.replayTime);
  const [view, setView] = useState<TimelineView>({ start: 0, end: 0, time: 0 });

  useEffect(() => {
    let frameId = 0;
    let previous = 0;
    const update = (now: number): void => {
      if (now - previous >= 100) {
        const runtime = runtimeRef.current;
        const history = runtime?.history.toArray() ?? [];
        const start = history[0]?.time ?? 0;
        const end = history.at(-1)?.time ?? 0;
        setView({ start, end, time: runtime?.replayTime ?? runtime?.latest?.time ?? 0 });
        previous = now;
      }
      frameId = requestAnimationFrame(update);
    };
    frameId = requestAnimationFrame(update);
    return () => cancelAnimationFrame(frameId);
  }, [runtimeRef]);

  const togglePlayback = (): void => {
    if (replayTime !== null) resumeLive();
    setPaused(!paused);
  };
  const duration = Math.max(0, view.end - view.start);

  return (
    <div className="timeline-bar">
      <button type="button" className="transport-play" aria-label={paused ? '继续仿真' : '暂停仿真'} onClick={togglePlayback}>{paused ? '▶' : 'Ⅱ'}</button>
      <span className="font-mono text-xs text-slate-300">{view.time.toFixed(2)} s</span>
      <input
        className="timeline-range"
        aria-label="仿真回放时间轴"
        type="range"
        min={view.start}
        max={Math.max(view.start + 0.01, view.end)}
        step={0.005}
        value={Math.max(view.start, Math.min(view.end, view.time))}
        onChange={(event) => seek(Number(event.target.value))}
      />
      {replayTime !== null && <button type="button" className="live-return" onClick={resumeLive}>返回实时</button>}
      <span className="text-[10px] text-slate-500">回放 {duration.toFixed(1)} s</span>
    </div>
  );
}
