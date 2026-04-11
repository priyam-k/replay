import { useEffect, useState } from 'react';
import type { SkeletonFrame } from '../types';
import { useMockFeed } from './useMockFeed';

const WS_URL = import.meta.env.VITE_WS_URL as string | undefined;

function useWsFeed(url: string | undefined): SkeletonFrame | null {
  const [frame, setFrame] = useState<SkeletonFrame | null>(null);

  useEffect(() => {
    if (!url) return;
    let ws: WebSocket | null = null;
    let retry: number | null = null;
    let cancelled = false;

    const connect = () => {
      ws = new WebSocket(url);
      ws.onmessage = (ev) => {
        try {
          setFrame(JSON.parse(ev.data));
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        if (cancelled) return;
        retry = window.setTimeout(connect, 1000);
      };
      ws.onerror = () => ws?.close();
    };
    connect();

    return () => {
      cancelled = true;
      if (retry) clearTimeout(retry);
      ws?.close();
    };
  }, [url]);

  return frame;
}

export function useSkeletonFeed(): { frame: SkeletonFrame | null; source: 'mock' | 'ws' } {
  const mock = useMockFeed();
  const ws = useWsFeed(WS_URL);

  if (WS_URL) return { frame: ws, source: 'ws' };
  return { frame: mock, source: 'mock' };
}
