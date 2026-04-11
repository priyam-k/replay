import { useCallback, useEffect, useRef, useState } from 'react';
import type { SkeletonFrame } from '../types';
import { useMockFeed } from './useMockFeed';

const WS_URL = (import.meta.env.VITE_WS_URL as string | undefined) ?? 'ws://localhost:8765';

export type AxisLabel = '+X' | '-X' | '+Y' | '-Y' | '+Z' | '-Z' | '0';
export type AxisRemaps = Record<string, [AxisLabel, AxisLabel, AxisLabel]>;

interface WsFeedResult {
  frame: SkeletonFrame | null;
  calibrate: () => void;
  axisRemaps: AxisRemaps;
  sendRemap: (imuName: string, axes: [AxisLabel, AxisLabel, AxisLabel]) => void;
  calibrationProgress: number;
  sendMode: (mode: 'arm' | 'leg') => void;
}

function useWsFeed(url: string | undefined): WsFeedResult {
  const [frame, setFrame] = useState<SkeletonFrame | null>(null);
  const [axisRemaps, setAxisRemaps] = useState<AxisRemaps>({});
  const [calibrationProgress, setCalibrationProgress] = useState(0);
  const wsRef = useRef<WebSocket | null>(null);

  useEffect(() => {
    if (!url) return;
    let retry: number | null = null;
    let cancelled = false;

    const connect = () => {
      const ws = new WebSocket(url);
      wsRef.current = ws;
      ws.onmessage = (ev) => {
        try {
          const data = JSON.parse(ev.data);
          if (data.type === 'axis_remaps') {
            setAxisRemaps(data.remaps);
          } else if (data.type === 'tracking_mode') {
            // Mode change acknowledgment — no action needed,
            // mode info is included in every frame via tracking_mode field
          } else {
            setFrame(data);
            // Extract calibration progress from frame data
            if (typeof data.calibration_progress === 'number') {
              setCalibrationProgress(data.calibration_progress);
            }
          }
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        // Only clear ref if it still points to THIS socket (prevents
        // React Strict Mode's double-mount from clobbering a newer connection)
        if (wsRef.current === ws) {
          wsRef.current = null;
        }
        if (cancelled) return;
        retry = window.setTimeout(connect, 1000);
      };
      ws.onerror = () => ws?.close();
    };
    connect();

    return () => {
      cancelled = true;
      if (retry) clearTimeout(retry);
      wsRef.current?.close();
      wsRef.current = null;
    };
  }, [url]);

  const calibrate = useCallback(() => {
    if (wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send('calibrate');
    }
  }, []);

  const sendRemap = useCallback((imuName: string, axes: [AxisLabel, AxisLabel, AxisLabel]) => {
    if (wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send(`remap:${imuName}:${axes.join(',')}`);
    }
  }, []);

  const sendMode = useCallback((mode: 'arm' | 'leg') => {
    if (wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send(`mode:${mode}`);
    }
  }, []);

  return { frame, calibrate, axisRemaps, sendRemap, calibrationProgress, sendMode };
}

export interface SkeletonFeed {
  frame: SkeletonFrame | null;
  source: 'mock' | 'ws';
  calibrate: () => void;
  axisRemaps: AxisRemaps;
  sendRemap: (imuName: string, axes: [AxisLabel, AxisLabel, AxisLabel]) => void;
  calibrationProgress: number;
  sendMode: (mode: 'arm' | 'leg') => void;
}

export function useSkeletonFeed(): SkeletonFeed {
  const mock = useMockFeed();
  const { frame: ws, calibrate, axisRemaps, sendRemap, calibrationProgress, sendMode } = useWsFeed(WS_URL);

  if (WS_URL) return { frame: ws, source: 'ws', calibrate, axisRemaps, sendRemap, calibrationProgress, sendMode };
  return { frame: mock, source: 'mock', calibrate, axisRemaps: {}, sendRemap: () => {}, calibrationProgress: 0, sendMode: () => {} };
}
