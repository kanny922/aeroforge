import { useEffect, useRef, useState } from 'react';
import type { ManualCommand } from '@aeroforge/control';
import { isManualKey, manualCommandFromKeys } from '../core/manual-input.js';
import { useSimulationStore } from '../state/store.js';

function isTypingTarget(target: EventTarget | null): boolean {
  return target instanceof HTMLInputElement || target instanceof HTMLSelectElement || target instanceof HTMLTextAreaElement || (target instanceof HTMLElement && target.isContentEditable);
}

/** 按住键接管领机，全部松开后交回自动航线；不拦截输入控件按键 */
export function useManualFlight(setManual: (command: ManualCommand | null) => void, resumeLive: () => void): boolean {
  const keysRef = useRef(new Set<string>());
  const [active, setActive] = useState(false);

  useEffect(() => {
    const send = (): void => {
      const keys = keysRef.current;
      const manual = keys.size > 0;
      setActive(manual);
      setManual(manual ? manualCommandFromKeys(keys) : null);
    };
    const keyDown = (event: KeyboardEvent): void => {
      if (!isManualKey(event.code) || isTypingTarget(event.target)) return;
      event.preventDefault();
      if (keysRef.current.size === 0) {
        resumeLive();
        useSimulationStore.setState({ paused: false });
      }
      keysRef.current.add(event.code);
      send();
    };
    const keyUp = (event: KeyboardEvent): void => {
      if (!keysRef.current.delete(event.code)) return;
      event.preventDefault();
      send();
    };
    const release = (): void => {
      keysRef.current.clear();
      send();
    };
    window.addEventListener('keydown', keyDown);
    window.addEventListener('keyup', keyUp);
    window.addEventListener('blur', release);
    return () => {
      window.removeEventListener('keydown', keyDown);
      window.removeEventListener('keyup', keyUp);
      window.removeEventListener('blur', release);
      release();
    };
  }, [resumeLive, setManual]);

  return active;
}
