export function ScoreMeter({ score }: { score: number }) {
  const clamped = Math.max(0, Math.min(100, score));
  const R = 70;
  const C = 2 * Math.PI * R;
  const offset = C * (1 - clamped / 100);
  const color = clamped >= 80 ? '#22d39a' : clamped >= 60 ? '#ffb020' : '#ff3b3b';

  return (
    <div className="flex flex-col items-center">
      <div className="text-[11px] tracking-[0.25em] text-iron-muted font-semibold">FORM SCORE</div>
      <div className="relative mt-3 h-[180px] w-[180px]">
        <svg viewBox="0 0 180 180" className="h-full w-full -rotate-90">
          <circle cx="90" cy="90" r={R} stroke="#1f2330" strokeWidth="10" fill="none" />
          <circle
            cx="90"
            cy="90"
            r={R}
            stroke={color}
            strokeWidth="10"
            fill="none"
            strokeLinecap="round"
            strokeDasharray={C}
            strokeDashoffset={offset}
            style={{ transition: 'stroke-dashoffset 200ms, stroke 200ms' }}
          />
        </svg>
        <div className="pointer-events-none absolute inset-0 flex items-center justify-center">
          <span className="font-mono text-[56px] font-bold leading-none" style={{ color }}>
            {Math.round(clamped)}
          </span>
        </div>
      </div>
    </div>
  );
}
