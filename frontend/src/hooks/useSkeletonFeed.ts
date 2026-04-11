import { useCallback, useEffect, useRef, useState } from 'react';
import type { DebugInputMessage, PoseFrame } from '../types';
import { useMockFeed } from './useMockFeed';

const WS_URL = import.meta.env.VITE_WS_URL as string | undefined;

type SendFn = (msg: DebugInputMessage) => void;
type FeedResult = { frame: PoseFrame | null; source: 'mock' | 'ws'; send: SendFn };

function useWsFeed(url: string | undefined): FeedResult {
  const [frame, setFrame] = useState<PoseFrame | null>(null);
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
          setFrame(JSON.parse(ev.data) as PoseFrame);
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        wsRef.current = null;
        if (cancelled) return;
        retry = window.setTimeout(connect, 1000);
      };
      ws.onerror = () => ws.close();
    };
    connect();

    return () => {
      cancelled = true;
      if (retry) clearTimeout(retry);
      wsRef.current?.close();
    };
  }, [url]);

  const send = useCallback<SendFn>((msg) => {
    if (wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify(msg));
    }
  }, []);

  return { frame, source: 'ws', send };
}

const noopSend: SendFn = () => {};

export function useSkeletonFeed(): FeedResult {
  const mock  = useMockFeed();
  const ws    = useWsFeed(WS_URL);

  if (WS_URL) return ws;
  return { frame: mock, source: 'mock', send: noopSend };
}
