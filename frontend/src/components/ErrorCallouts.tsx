export function ErrorCallouts({ errors }: { errors: string[] }) {
  return (
    <div className="flex flex-col gap-2">
      <div className="text-iron-muted tracking-widest mb-1" style={{ fontSize: '14px', letterSpacing: '3px' }}>
        ── ALERTS ──
      </div>

      {errors.length === 0 ? (
        <div
          className="border border-iron-good/40 bg-iron-good/5 px-3 py-2 text-iron-good glow-sm text-2xl tracking-widest"
          style={{ letterSpacing: '2px' }}
        >
          ▶ FORM LOCKED IN ◀
        </div>
      ) : (
        <ul className="flex flex-col gap-2">
          {errors.map((e) => (
            <li
              key={e}
              className="border border-iron-bad/50 bg-iron-bad/8 px-3 py-2 text-iron-bad text-2xl tracking-wider uppercase"
              style={{
                color: '#ff3b3b',
                borderColor: 'rgba(255,59,59,0.5)',
                background: 'rgba(255,59,59,0.06)',
                textShadow: '0 0 8px rgba(255,59,59,0.6)',
                letterSpacing: '2px',
              }}
            >
              ⚠ {e}
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}
