export function RepCounter({ reps }: { reps: number }) {
  return (
    <div className="flex flex-col items-center py-2">
      <div className="font-mono text-[88px] font-bold leading-none text-iron-text tabular-nums">
        {String(reps).padStart(2, '0')}
      </div>
      <div className="mt-2 text-[11px] tracking-[0.3em] text-iron-muted font-semibold">REPS</div>
    </div>
  );
}
