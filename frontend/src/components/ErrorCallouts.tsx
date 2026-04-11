export function ErrorCallouts({ errors }: { errors: string[] }) {
  return (
    <div>
      <div className="text-[11px] tracking-[0.3em] text-iron-muted font-semibold mb-3">ERRORS</div>
      {errors.length === 0 ? (
        <div className="rounded-sm border border-iron-good/40 bg-iron-good/10 px-3 py-2 text-[13px] tracking-widest text-iron-good font-semibold">
          FORM LOCKED IN
        </div>
      ) : (
        <ul className="flex flex-col gap-2">
          {errors.map((e) => (
            <li
              key={e}
              className="rounded-full border border-iron-accent/50 bg-iron-accent/10 px-3 py-1.5 text-[12px] font-semibold uppercase tracking-wider text-iron-accent"
            >
              {e}
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}
