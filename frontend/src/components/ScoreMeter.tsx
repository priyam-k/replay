export function ScoreMeter({ score }: { score: number }) {
  const clamped = Math.max(0, Math.min(100, score));
  const R = 66;
  const C = 2 * Math.PI * R;
  const offset = C * (1 - clamped / 100);

  const color =
    clamped >= 80 ? '#00ff41' : clamped >= 60 ? '#ffa500' : '#ff3b3b';
  const glowColor =
    clamped >= 80
      ? 'rgba(0,255,65,0.5)'
      : clamped >= 60
      ? 'rgba(255,165,0,0.5)'
      : 'rgba(255,59,59,0.5)';
  const grade =
    clamped >= 80 ? 'EXCELLENT' : clamped >= 60 ? 'NEEDS WORK' : 'BAD FORM';

  return (
    <div className="flex flex-col items-center w-full">
      <div className="text-iron-muted tracking-widest mb-2" style={{ fontSize: '14px', letterSpacing: '3px' }}>
        ── FORM SCORE ──
      </div>

      <div className="relative" style={{ width: 168, height: 168 }}>
        {/* Outer glow ring */}
        <svg
          viewBox="0 0 168 168"
          style={{ width: 168, height: 168, position: 'absolute', top: 0, left: 0 }}
          className="-rotate-90"
        >
          {/* Track */}
          <circle
            cx="84" cy="84" r={R}
            stroke="#0d2b0d"
            strokeWidth="8"
            fill="none"
          />
          {/* Tick marks */}
          {Array.from({ length: 10 }, (_, i) => {
            const angle = (i / 10) * Math.PI * 2 - Math.PI / 2;
            const x1 = 84 + (R - 12) * Math.cos(angle);
            const y1 = 84 + (R - 12) * Math.sin(angle);
            const x2 = 84 + (R + 4) * Math.cos(angle);
            const y2 = 84 + (R + 4) * Math.sin(angle);
            return (
              <line key={i} x1={x1} y1={y1} x2={x2} y2={y2}
                stroke="#0d2b0d" strokeWidth="2" />
            );
          })}
          {/* Progress arc */}
          <circle
            cx="84" cy="84" r={R}
            stroke={color}
            strokeWidth="6"
            fill="none"
            strokeLinecap="square"
            strokeDasharray={C}
            strokeDashoffset={offset}
            style={{
              transition: 'stroke-dashoffset 250ms linear, stroke 250ms linear',
              filter: `drop-shadow(0 0 6px ${glowColor}) drop-shadow(0 0 12px ${glowColor})`,
            }}
          />
        </svg>

        {/* Score number */}
        <div
          className="absolute inset-0 flex flex-col items-center justify-center"
          style={{ color }}
        >
          <span
            className="font-pixel tabular-nums leading-none glow"
            style={{ fontSize: '36px', color }}
          >
            {String(Math.round(clamped)).padStart(3, '0')}
          </span>
          <span className="text-xl tracking-widest mt-1" style={{ color, opacity: 0.7 }}>
            {grade}
          </span>
        </div>
      </div>
    </div>
  );
}
