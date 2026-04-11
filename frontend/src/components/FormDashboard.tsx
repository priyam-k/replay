import type { SkeletonFrame } from '../types';
import { ScoreMeter } from './ScoreMeter';
import { RepCounter } from './RepCounter';
import { ErrorCallouts } from './ErrorCallouts';

function Panel({ children, className = '' }: { children: React.ReactNode; className?: string }) {
  return (
    <div className={`border border-iron-border bg-iron-panel ${className}`}>{children}</div>
  );
}

export function FormDashboard({ frame }: { frame: SkeletonFrame | null }) {
  const score = frame?.form.score ?? 0;
  const reps = frame?.form.rep_count ?? 0;
  const errors = frame?.form.errors ?? [];

  return (
    <div className="flex h-full flex-col gap-4">
      <Panel className="flex flex-col items-center p-5">
        <ScoreMeter score={score} />
      </Panel>

      <Panel className="flex items-center justify-center">
        <RepCounter reps={reps} />
      </Panel>

      <Panel className="flex-1 p-5">
        <ErrorCallouts errors={errors} />
      </Panel>

      <Panel className="flex items-center justify-between px-4 py-3">
        <div className="flex items-center gap-2">
          <span className="relative flex h-2.5 w-2.5">
            <span className="absolute inline-flex h-full w-full animate-ping rounded-full bg-iron-accent opacity-75" />
            <span className="relative inline-flex h-2.5 w-2.5 rounded-full bg-iron-accent" />
          </span>
          <span className="text-[11px] tracking-[0.3em] font-semibold text-iron-muted">RECORDING</span>
        </div>
        <span className="font-mono text-[11px] text-iron-muted">IRONFORM v0.1</span>
      </Panel>
    </div>
  );
}
