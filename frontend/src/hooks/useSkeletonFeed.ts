import { useCallback, useEffect, useRef, useState } from 'react';
import type { DebugInputMessage, PoseFrame } from '../types';
import { useMockFeed } from './useMockFeed';

const WS_URL = import.meta.env.VITE_WS_URL as string | undefined;

export type FeedSource = 'mock' | 'ws' | 'connecting';

type SendFn = (msg: DebugInputMessage) => void;
export type FeedResult = { frame: PoseFrame | null; source: FeedSource; send: SendFn };

const noopSend: SendFn = () => {};

function useWsFeed(url: string | undefined): FeedResult {
  const [frame, setFrame] = useState<PoseFrame | null>(null);
  const [connected, setConnected] = useState(false);
  const wsRef = useRef<WebSocket | null>(null);

  useEffect(() => {
    if (!url) return;
    let cancelled = false;
    let retry: number | null = null;

    const connect = () => {
      const ws = new WebSocket(url);
      wsRef.current = ws;

      ws.onopen = () => {
        if (!cancelled) setConnected(true);
      };
      ws.onmessage = (ev) => {
        try {
          if (!cancelled) setFrame(JSON.parse(ev.data) as PoseFrame);
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        wsRef.current = null;
        if (!cancelled) {
          setConnected(false);
          retry = window.setTimeout(connect, 1000);
        }
      };
      ws.onerror = () => ws.close();
    };
    connect();

    return () => {
      cancelled = true;
      if (retry) clearTimeout(retry);
      wsRef.current?.close();
      wsRef.current = null;
    };
  }, [url]);

  const send = useCallback<SendFn>((msg) => {
    if (wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify(msg));
    }
  }, []);

  return {
    frame,
    source: connected ? 'ws' : 'connecting',
    send,
  };
}

export function useSkeletonFeed(): FeedResult {
  // Only run the mock feed when there's no WS URL configured.
  // useMockFeed still gets called (hooks can't be conditional) but won't
  // spin up its RAF loop when enabled=false.
  const mock = useMockFeed(!WS_URL);
  const ws   = useWsFeed(WS_URL);

  if (WS_URL) return ws;
  return { frame: mock, source: 'mock', send: noopSend };
}
