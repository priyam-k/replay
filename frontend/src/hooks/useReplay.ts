import { useCallback, useEffect, useRef, useState } from 'react';
import type { Recording, SkeletonFrame } from '../types';

/** Binary-search for the closest recorded frame at absolute timestamp `targetT`. */
function frameAt(recording: Recording, targetT: number): SkeletonFrame {
  let lo = 0;
  let hi = recording.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (recording[mid].t < targetT) lo = mid + 1;
    else hi = mid;
  }
  return recording[lo].frame;
}

export interface ReplayControls {
  frame: SkeletonFrame | null;
  /** Current playhead position in seconds from the start of the recording. */
  playhead: number;
  /** Total duration of the recording in seconds. */
  duration: number;
  playing: boolean;
  play: () => void;
  pause: () => void;
  seek: (seconds: number) => void;
}

/**
 * Plays back a Recording snapshot at real-time speed.
 * Pass `null` when not in replay mode — all returned values will be inert.
 */
export function useReplay(recording: Recording | null): ReplayControls {
  const [playhead, setPlayhead] = useState(0);
  const [playing, setPlaying] = useState(false);
  const rafRef = useRef<number>(0);
  const lastRealRef = useRef<number>(0);

  const duration =
    recording && recording.length >= 2
      ? (recording[recording.length - 1].t - recording[0].t) / 1000
      : 0;

  // Reset playhead when a new recording is loaded
  useEffect(() => {
    if (recording) {
      setPlayhead(0);
      setPlaying(true); // auto-play when entering replay
    }
  }, [recording]);

  // RAF playback loop
  useEffect(() => {
    if (!playing || !recording || duration === 0) return;

    lastRealRef.current = performance.now();

    const tick = () => {
      const now = performance.now();
      const delta = (now - lastRealRef.current) / 1000;
      lastRealRef.current = now;

      setPlayhead((prev) => {
        const next = prev + delta;
        if (next >= duration) {
          setPlaying(false);
          return duration;
        }
        return next;
      });

      rafRef.current = requestAnimationFrame(tick);
    };

    rafRef.current = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafRef.current);
  }, [playing, recording, duration]);

  const frame =
    recording && recording.length > 0
      ? frameAt(recording, recording[0].t + playhead * 1000)
      : null;

  const play = useCallback(() => {
    // If we're at (or past) the end, restart from the beginning
    setPlayhead((prev) => (prev >= duration ? 0 : prev));
    setPlaying(true);
  }, [duration]);
  const pause = useCallback(() => setPlaying(false), []);
  const seek = useCallback(
    (seconds: number) => setPlayhead(Math.max(0, Math.min(duration, seconds))),
    [duration],
  );

  return { frame, playhead, duration, playing, play, pause, seek };
}
