export function RepCounter({ reps }: { reps: number }) {
  return (
    <div className="flex flex-col items-center w-full py-3">
      <div className="text-iron-muted tracking-widest mb-1" style={{ fontSize: '14px', letterSpacing: '3px' }}>
        ── REPS ──
      </div>
      <div
        className="font-pixel text-iron-accent glow-lg tabular-nums leading-none"
        style={{ fontSize: '64px' }}
      >
        {String(reps).padStart(2, '0')}
      </div>
      <div className="text-iron-muted text-xl tracking-widest mt-1">
        COMPLETED
      </div>
    </div>
  );
}
