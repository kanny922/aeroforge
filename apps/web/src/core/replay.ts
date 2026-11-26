/** 在按时间升序排列的快照中选取回放时刻的相邻帧 */
export function selectReplayPair<T extends { readonly time: number }>(history: readonly T[], time: number): { readonly before: T; readonly after: T } | null {
  if (history.length === 0) return null;
  if (history.length === 1) return { before: history[0]!, after: history[0]! };
  const clamped = Math.max(history[0]!.time, Math.min(history.at(-1)!.time, time));
  let afterIndex = history.findIndex((snapshot) => snapshot.time >= clamped);
  if (afterIndex <= 0) afterIndex = 1;
  return { before: history[afterIndex - 1]!, after: history[afterIndex]! };
}

export function nearestSnapshotIndex(history: readonly { readonly time: number }[], time: number): number {
  if (history.length === 0) return -1;
  let nearest = 0;
  let distance = Infinity;
  history.forEach((snapshot, index) => {
    const candidate = Math.abs(snapshot.time - time);
    if (candidate < distance) {
      distance = candidate;
      nearest = index;
    }
  });
  return nearest;
}
