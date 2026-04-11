import { useCallback, useRef, useState } from 'react';
import type { DebugInputMessage, SensorAngles } from '../types';

const SENSORS: { id: string; label: string }[] = [
  { id: 'chest',        label: 'Chest' },
  { id: 'leftUpperArm', label: 'L. Upper Arm' },
  { id: 'leftForearm',  label: 'L. Forearm' },
];

const AXES: { key: keyof SensorAngles; label: string; min: number; max: number }[] = [
  { key: 'pitch', label: 'Pitch', min: -90,  max: 90  },
  { key: 'roll',  label: 'Roll',  min: -180, max: 180 },
  { key: 'yaw',   label: 'Yaw',   min: -180, max: 180 },
];

type SensorState = Record<string, SensorAngles>;

const DEFAULT_ANGLES: SensorAngles = { pitch: 0, roll: 0, yaw: 0 };

function makeDefault(): SensorState {
  return Object.fromEntries(SENSORS.map((s) => [s.id, { ...DEFAULT_ANGLES }]));
}

interface Props {
  send: (msg: DebugInputMessage) => void;
  disabled?: boolean;
}

export function DebugPanel({ send, disabled }: Props) {
  const [open,    setOpen]    = useState(false);
  const [sensors, setSensors] = useState<SensorState>(makeDefault);
  const rafRef = useRef<number | null>(null);
  const pendingRef = useRef<SensorState>(makeDefault());

  const flush = useCallback(() => {
    send({ type: 'debug_input', sensors: pendingRef.current });
    rafRef.current = null;
  }, [send]);

  const handleSlider = (sensorId: string, axis: keyof SensorAngles, value: number) => {
    const next: SensorState = {
      ...sensors,
      [sensorId]: { ...sensors[sensorId], [axis]: value },
    };
    setSensors(next);
    pendingRef.current = next;
    if (rafRef.current === null) {
      rafRef.current = requestAnimationFrame(flush);
    }
  };

  const reset = () => {
    const def = makeDefault();
    setSensors(def);
    pendingRef.current = def;
    send({ type: 'debug_input', sensors: def });
  };

  return (
    <div className="border border-iron-border bg-iron-panel">
      {/* Header */}
      <button
        onClick={() => setOpen((o) => !o)}
        className="flex w-full items-center justify-between px-4 py-3 text-left hover:bg-iron-border/30 transition-colors"
      >
        <div className="flex items-center gap-2">
          <span className="text-[11px] tracking-[0.3em] font-semibold text-iron-muted">DEBUG INPUT</span>
          {disabled && (
            <span className="text-[10px] tracking-wider text-iron-warn/80">(mock mode)</span>
          )}
        </div>
        <span className="font-mono text-[11px] text-iron-muted">{open ? '▲' : '▼'}</span>
      </button>

      {open && (
        <div className="border-t border-iron-border px-4 py-3 space-y-4">
          {SENSORS.map((sensor) => (
            <div key={sensor.id}>
              <div className="mb-2 text-[10px] tracking-[0.25em] font-semibold text-iron-text/60 uppercase">
                {sensor.label}
              </div>
              <div className="space-y-2">
                {AXES.map(({ key, label, min, max }) => (
                  <SliderRow
                    key={key}
                    label={label}
                    value={sensors[sensor.id][key]}
                    min={min}
                    max={max}
                    disabled={!!disabled}
                    onChange={(v) => handleSlider(sensor.id, key, v)}
                  />
                ))}
              </div>
            </div>
          ))}

          <button
            onClick={reset}
            disabled={!!disabled}
            className="w-full border border-iron-border py-1.5 text-[11px] tracking-[0.2em] text-iron-muted hover:text-iron-text hover:border-iron-text/40 disabled:opacity-40 transition-colors"
          >
            RESET
          </button>
        </div>
      )}
    </div>
  );
}

function SliderRow({
  label,
  value,
  min,
  max,
  disabled,
  onChange,
}: {
  label: string;
  value: number;
  min: number;
  max: number;
  disabled: boolean;
  onChange: (v: number) => void;
}) {
  return (
    <div className="flex items-center gap-3">
      <span className="w-8 text-[10px] text-iron-muted shrink-0">{label}</span>
      <input
        type="range"
        min={min}
        max={max}
        step={1}
        value={value}
        disabled={disabled}
        onChange={(e) => onChange(Number(e.target.value))}
        className="flex-1 h-0.5 cursor-pointer accent-[#ff3b3b] disabled:opacity-40"
      />
      <span className="w-10 text-right font-mono text-[11px] text-iron-text tabular-nums">
        {value > 0 ? '+' : ''}{value}°
      </span>
    </div>
  );
}
