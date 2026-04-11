import { useCallback, useEffect, useRef } from 'react';
import type { Recording, SkeletonFrame } from '../types';

/** Maximum frames to keep in the rolling buffer (~90 s at 30 fps). */
const MAX_FRAMES = 2700;

/**
 * Continuously records incoming live frames into a rolling buffer.
 * Call `snapshot()` to capture the current buffer as an immutable Recording
 * that can be handed to `useReplay`.
 */
export function useRecording(liveFrame: SkeletonFrame | null) {
  const bufferRef = useRef<Recording>([]);

  useEffect(() => {
    if (!liveFrame) return;
    bufferRef.current.push({ frame: liveFrame, t: performance.now() });
    if (bufferRef.current.length > MAX_FRAMES) {
      bufferRef.current.shift();
    }
  }, [liveFrame]);

  /** Returns a shallow copy of the current buffer, safe to pass to useReplay. */
  const snapshot = useCallback((): Recording => [...bufferRef.current], []);

  return { snapshot };
}
