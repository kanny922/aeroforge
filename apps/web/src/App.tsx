/** 应用外壳：顶栏 + 左控制面板 + 延迟加载的 3D 场景。 */

import { lazy, Suspense, type ReactNode } from 'react';
import { useSimulation } from './simulation/use-simulation.js';
import { useSimulationStore } from './state/store.js';
import { HudOverlay } from './hud/HudOverlay.js';
import { Timeline } from './simulation/Timeline.js';
import { CameraPreview } from './simulation/CameraPreview.js';
import { useManualFlight } from './simulation/use-manual-flight.js';

const SceneCanvas = lazy(() => import('./scene/SceneCanvas.js').then((module) => ({ default: module.SceneCanvas })));

function SectionTitle({ children }: { readonly children: ReactNode }) {
  return <h2 className="mb-2 text-[11px] font-semibold uppercase tracking-[0.16em] text-slate-400">{children}</h2>;
}

function Segmented<T extends string>({ value, options, onChange }: {
  readonly value: T;
  readonly options: readonly { readonly value: T; readonly label: string; readonly disabled?: boolean }[];
  readonly onChange: (value: T) => void;
}) {
  return (
    <div className="segmented" role="group">
      {options.map((option) => (
        <button
          key={option.value}
          type="button"
          disabled={option.disabled}
          title={option.disabled ? 'EKF 闭环发散，见 control/lqr.ts' : undefined}
          className={value === option.value ? 'is-active' : ''}
          onClick={() => onChange(option.value)}
        >
          {option.label}
        </button>
      ))}
    </div>
  );
}

function Toggle({ checked, onChange, label }: { readonly checked: boolean; readonly onChange: (checked: boolean) => void; readonly label: string }) {
  return (
    <label className="flex cursor-pointer items-center justify-between gap-3 py-1 text-sm text-slate-200">
      <span>{label}</span>
      <input className="toggle" type="checkbox" checked={checked} onChange={(event) => onChange(event.target.checked)} />
    </label>
  );
}

export default function App() {
  const { runtimeRef, singleStep, reset, setManual, seek, resumeLive } = useSimulation();
  const store = useSimulationStore();
  const stats = store.stats;
  const manualActive = useManualFlight(setManual, resumeLive);
  const togglePaused = (): void => {
    if (store.replayTime !== null) resumeLive();
    store.setPaused(!store.paused);
  };

  return (
    <div className="app-shell">
      <header className="topbar">
        <div className="brand">
          <span className="brand-mark" aria-hidden="true">AF</span>
          <div>
            <div className="text-sm font-semibold tracking-[0.12em] text-slate-100">翼境 AEROFORGE</div>
            <div className="text-[10px] tracking-wider text-slate-500">无人机算法验证平台 · 200 Hz 物理内核</div>
          </div>
        </div>
        <div className="top-stats" aria-label="实时运行统计">
          <span><b>{stats.fps.toFixed(0)}</b> FPS</span>
          <span><b>{stats.physicsHz.toFixed(0)}</b> PHYS HZ</span>
          <span><b>{stats.simTime.toFixed(1)}</b> SIM s</span>
          <span><b>{store.timeScale.toFixed(1)}×</b> RATE</span>
          <span className={stats.droppedSteps > 0 ? 'text-amber-400' : 'text-emerald-400'}><b>{stats.droppedSteps}</b> DROP</span>
          <span><b>{stats.drawCalls}</b> CALLS</span>
        </div>
        {store.crash && (
          <div className="live-badge is-crash" role="status">
            <i /> 炸机 ×{store.crash.count} · {store.crash.impactSpeed.toFixed(1)} m/s
          </div>
        )}
        <div className={`live-badge ${store.replayTime !== null ? 'is-replay' : ''}`}><i /> {store.replayTime !== null ? 'REPLAY' : 'LIVE'}</div>
      </header>

      <main className="workspace">
        <aside className="control-panel" aria-label="仿真控制">
          <div className="panel-heading">
            <span>任务配置</span>
            <span className="text-[10px] text-slate-500">TASK / 01</span>
          </div>

          <section className="panel-section">
            <SectionTitle>训练关卡</SectionTitle>
            <Segmented value={store.course} options={[{ value: 'square', label: '方形航线' }, { value: 'gate', label: '穿门' }]} onChange={store.setCourse} />
            <p className="mt-2 text-[11px] leading-relaxed text-slate-500">
              {store.course === 'square'
                ? `4 × 4 m 闭合航线 · ${store.aircraftCount} 架`
                : `18 m 直线航线 · ${store.aircraftCount} 架穿门`}
            </p>
          </section>

          <section className="panel-section">
            <SectionTitle>控制器</SectionTitle>
            <Segmented value={store.controller} options={[{ value: 'pid', label: 'Cascade PID' }, { value: 'se3', label: 'SE(3)' }, { value: 'lqr', label: 'LQR', disabled: true }]} onChange={(kind) => { if (kind !== 'lqr') store.setController(kind); }} />
            <p className="mt-2 text-[11px] text-slate-500">EKF 估计闭环 · 400 Hz 传感器 / 200 Hz 物理</p>
          </section>

          <section className="panel-section">
            <SectionTitle>估计器</SectionTitle>
            <Segmented value={store.estimator} options={[{ value: 'ekf', label: '15 维 EKF' }, { value: 'truth', label: '真值旁路' }]} onChange={store.setEstimator} />
          </section>

          <section className="panel-section">
            <SectionTitle>风场 · 稳态北向</SectionTitle>
            <div className="mb-1 flex items-baseline justify-between text-sm">
              <span className="text-slate-300">meanWind</span><b className="font-mono text-cyan-300">{store.windMean.toFixed(1)} m/s</b>
            </div>
            <input aria-label="稳态风速" className="range" type="range" min={0} max={8} step={0.1} value={store.windMean} onChange={(event) => store.setWindMean(Number(event.target.value))} />
          </section>

          <section className="panel-section">
            <SectionTitle>传感器</SectionTitle>
            <Toggle label="GPS / 多普勒 5 Hz" checked={store.sensors.gps} onChange={(enabled) => store.setSensor('gps', enabled)} />
            <Toggle label="气压计 50 Hz" checked={store.sensors.barometer} onChange={(enabled) => store.setSensor('barometer', enabled)} />
            <Toggle label="磁力计 100 Hz" checked={store.sensors.magnetometer} onChange={(enabled) => store.setSensor('magnetometer', enabled)} />
          </section>

          <section className="panel-section">
            <SectionTitle>时间控制</SectionTitle>
            <div className="mb-3 flex items-center justify-between text-sm text-slate-300">
              <label htmlFor="time-scale">时间倍率</label>
              <select id="time-scale" className="select" value={store.timeScale} onChange={(event) => store.setTimeScale(Number(event.target.value))}>
                {[0.1, 0.5, 1, 2, 4].map((scale) => <option key={scale} value={scale}>{scale.toFixed(1)}×</option>)}
              </select>
            </div>
            <div className="transport">
              <button className={`btn ${store.paused ? 'btn-primary' : ''}`} type="button" onClick={togglePaused}>{store.paused ? '继续' : '暂停'}</button>
              <button className="btn" type="button" disabled={!store.paused} onClick={singleStep}>单步</button>
              <button className="btn" type="button" onClick={reset}>重置</button>
            </div>
          </section>

          <section className="panel-section">
            <SectionTitle>场景</SectionTitle>
            <Segmented value={store.timeOfDay} options={[{ value: 'day', label: '白昼' }, { value: 'night', label: '夜间' }]} onChange={store.setTimeOfDay} />
            <div className="mt-2"><Segmented value={store.terrainMode} options={[{ value: 'flat', label: '平地训练场' }, { value: 'terrain', label: '地形起伏' }]} onChange={store.setTerrainMode} /></div>
            <div className="mt-3"><Segmented value={store.cameraMode} options={[{ value: 'follow', label: '跟随' }, { value: 'free', label: '自由' }, { value: 'nose', label: '机头' }]} onChange={store.setCameraMode} /></div>
          </section>

          <section className="panel-section">
            <SectionTitle>视觉传感器</SectionTitle>
            <Toggle label="相机 Worker" checked={store.cameraEnabled} onChange={store.setCameraEnabled} />
            <div className="mt-1 flex items-center justify-between gap-3 text-xs text-slate-400">
              <span>默认关相机（无视觉任务）</span>
              <select aria-label="相机分辨率" className="select" value={store.cameraResolution} onChange={(event) => store.setCameraResolution(Number(event.target.value) as 160 | 320)}>
                <option value={160}>160×120</option><option value={320}>320×240</option>
              </select>
            </div>
          </section>
        </aside>

        <section className="viewport" aria-label="三维仿真视口">
          <Suspense fallback={<div className="scene-loading" role="status"><b>AEROFORGE</b><span>正在载入三维场景…</span></div>}>
            <SceneCanvas runtimeRef={runtimeRef} />
          </Suspense>
          <div className="viewport-label">
            <span className="text-cyan-300">●</span> {store.course.toUpperCase()} / {store.aircraftCount} AIRCRAFT
          </div>
          <div className="viewport-help">{manualActive ? '手动接管 · WASD 横滚/俯仰 · Q/E 降/升 · 方向键偏航' : 'WASD + QE 手动飞 · 拖拽自由视角 · 渲染只读快照'}</div>
          <CameraPreview runtimeRef={runtimeRef} />
          <HudOverlay runtimeRef={runtimeRef} />
          <Timeline runtimeRef={runtimeRef} seek={seek} resumeLive={resumeLive} />
        </section>
      </main>
    </div>
  );
}
