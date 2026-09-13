import { useState } from 'preact/hooks';
import { Button, tokens } from '@variegated-coffee/ui';

/** The two machine-wide switches behind the empty-tank interlock. */
export interface EmptyTankInterlock {
  preventStart: boolean;
  allowContinue: boolean;
}

interface EmptyTankInterlockEditorProps {
  value: EmptyTankInterlock;
  onSave: (value: EmptyTankInterlock) => void;
  onCancel: () => void;
}

/**
 * The switches, their labels and the caveat each carries.
 *
 * A module-level descriptor array rather than markup per row, copying `BrewActionsEditor`: the
 * generated schema gives booleans and nothing else, so the human wording has to live somewhere.
 */
const SWITCHES: {
  key: keyof EmptyTankInterlock;
  label: string;
  hint: string;
}[] = [
  {
    key: 'preventStart',
    label: 'Refuse to start when the tank is empty',
    hint:
      'brewing, running a routine and pulling hot water are all refused. Without this the pump runs dry, which is what it is for',
  },
  {
    key: 'allowContinue',
    label: 'Let a running routine finish',
    hint:
      'a shot whose puck is already wet is better finished than abandoned, so a routine already going is allowed to complete. This governs routines only — the service boiler stops filling the moment the tank reads empty, whatever this says',
  },
];

/**
 * Whether an empty supply tank stops the machine, and what it does about work already in
 * progress.
 *
 * Two checkboxes rather than a mode select, for `BrewActionsEditor`'s reason: they are
 * genuinely independent, and flattening them into named modes would read as a choice between
 * alternatives.
 *
 * The threshold the guard compares against is not here. It lives with the tank, because it is a
 * property of that tank's sensor rather than of the machine — and the panel deliberately offers
 * neither number, only these switches.
 */
export const EmptyTankInterlockEditor = ({
  value,
  onSave,
  onCancel,
}: EmptyTankInterlockEditorProps) => {
  const [local, setLocal] = useState<EmptyTankInterlock>({ ...value });

  const toggle = (key: keyof EmptyTankInterlock) => {
    setLocal(current => ({ ...current, [key]: !current[key] }));
  };

  return (
    <div>
      <p style={{ color: tokens.color.inkMuted, fontSize: '0.9rem', marginTop: 0 }}>
        What the machine does when the supply tank runs dry. Saved on the machine, and applied to
        every water operation including the ones a routine or this browser starts.
      </p>

      <fieldset
        style={{
          border: `1px solid ${tokens.color.border}`,
          borderRadius: tokens.radius.sm,
          padding: tokens.space.md,
        }}
      >
        <legend style={{ padding: `0 ${tokens.space.xs}`, fontSize: '0.9rem' }}>
          When the tank is empty
        </legend>
        {SWITCHES.map(sw => (
          <label
            key={sw.key}
            style={{
              display: 'flex',
              alignItems: 'baseline',
              gap: tokens.space.sm,
              marginBottom: tokens.space.sm,
              cursor: 'pointer',
            }}
          >
            <input type="checkbox" checked={local[sw.key]} onChange={() => toggle(sw.key)} />
            <span>
              {sw.label}
              <span style={{ color: tokens.color.inkMuted, fontSize: '0.85rem' }}>
                {' '}&mdash; {sw.hint}
              </span>
            </span>
          </label>
        ))}
      </fieldset>

      {/*
        No warning for turning the guard off. Running from a jug, or plumbed to mains, is a real
        configuration -- and an alert on a valid choice is an alert people learn to click past.
        The panel's own Tank guard row says which way it is set.
      */}

      <div
        style={{
          display: 'flex',
          gap: tokens.space.sm,
          justifyContent: 'flex-end',
          marginTop: tokens.space.lg,
        }}
      >
        <Button variant="secondary" onClick={onCancel}>
          Cancel
        </Button>
        <Button variant="primary" onClick={() => onSave(local)}>
          Save changes
        </Button>
      </div>
    </div>
  );
};
