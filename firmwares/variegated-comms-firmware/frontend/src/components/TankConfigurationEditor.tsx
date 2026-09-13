import { useState } from 'preact/hooks';
import { Button, tokens } from '@variegated-coffee/ui';
import { TankConfiguration } from '../schemas/schemas';
import { NumberField } from './NumberField';

interface TankConfigurationEditorProps {
  configuration: TankConfiguration;
  onSave: (config: TankConfiguration) => void;
  onCancel: () => void;
}

/**
 * The two level thresholds a tank carries.
 *
 * # Why the numbers are here and not on the panel
 *
 * These are interlock thresholds, and `MENU-STRUCTURE.md` §5 keeps them off the machine's own
 * four-button panel: the mistake at the far end of one is a dry-fired element. The switch that
 * turns the guard on is a panel row, because whether a machine is fed from a tank can change
 * without rebuilding it. The number describing how that tank reads cannot.
 *
 * # The Kalman parameters are carried, not edited
 *
 * `SetTankConfiguration` replaces the whole struct, so this editor has to hand back the filter
 * it was given. Dropping it would clear a filter as a side effect of saving a threshold, which
 * is the kind of loss nothing downstream would report.
 */
export const TankConfigurationEditor = ({
  configuration,
  onSave,
  onCancel,
}: TankConfigurationEditorProps) => {
  const [emptyEnabled, setEmptyEnabled] = useState(
    configuration.empty_threshold !== null && configuration.empty_threshold !== undefined
  );
  const [emptyThreshold, setEmptyThreshold] = useState(configuration.empty_threshold ?? 20);

  const [warnEnabled, setWarnEnabled] = useState(
    configuration.low_level_warning_threshold !== null &&
      configuration.low_level_warning_threshold !== undefined
  );
  const [warnThreshold, setWarnThreshold] = useState(
    configuration.low_level_warning_threshold ?? 25
  );

  const [invalidFields, setInvalidFields] = useState<Record<string, true>>({});
  const invalid = Object.keys(invalidFields).length > 0;

  const validity = (key: string) => (valid: boolean) =>
    setInvalidFields(prev => {
      if (valid) {
        const { [key]: _unused, ...rest } = prev;
        return rest;
      }
      return { ...prev, [key]: true };
    });

  /*
   * A warning threshold at or below the empty threshold would never fire: the guard refuses
   * first. Checked across the fields because neither is wrong on its own, and the firmware
   * would not complain -- it would simply never warn.
   */
  const warningUnreachable = emptyEnabled && warnEnabled && warnThreshold <= emptyThreshold;

  const handleSave = () => {
    if (invalid || warningUnreachable) return;
    onSave({
      ...configuration,
      empty_threshold: emptyEnabled ? emptyThreshold : null,
      low_level_warning_threshold: warnEnabled ? warnThreshold : null,
    });
  };

  return (
    <div>
      <p style={{ color: tokens.color.inkMuted, fontSize: '0.9rem', marginTop: 0 }}>
        Where this tank counts as empty, and where it starts warning. Both are a percentage of
        the level the sensor reports.
      </p>

      <div style={{ marginBottom: tokens.space.lg }}>
        <label
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: tokens.space.sm,
            cursor: 'pointer',
          }}
        >
          <input
            type="checkbox"
            checked={emptyEnabled}
            onChange={e => setEmptyEnabled((e.target as HTMLInputElement).checked)}
            style={{ width: '1.2rem', height: '1.2rem' }}
          />
          <span style={{ fontSize: '0.95rem', fontWeight: 500 }}>Set an empty threshold</span>
        </label>
        <div
          style={{
            fontSize: '0.75rem',
            color: tokens.color.inkMuted,
            marginTop: tokens.space.xs,
          }}
        >
          Without one the interlock never fires, whatever the switches say — the machine has
          nothing to compare the level against.
        </div>
      </div>

      {emptyEnabled && (
        <div style={{ marginBottom: tokens.space.lg }}>
          {/*
            `min` is 0, and null-ness comes from the checkbox above rather than from the value
            being falsy. That is the bug `PumpConfigurationEditor` records: `parseFloat(v) ||
            null` made a typed `0` into `null`, so a threshold of zero could not be set.
          */}
          <NumberField
            label="Empty below"
            unit="%"
            value={emptyThreshold}
            onChange={setEmptyThreshold}
            onValidityChange={validity('empty_threshold')}
            min={0}
            max={100}
            help="Below this the tank counts as empty and water operations are refused."
          />
        </div>
      )}

      <div style={{ marginBottom: tokens.space.lg }}>
        <label
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: tokens.space.sm,
            cursor: 'pointer',
          }}
        >
          <input
            type="checkbox"
            checked={warnEnabled}
            onChange={e => setWarnEnabled((e.target as HTMLInputElement).checked)}
            style={{ width: '1.2rem', height: '1.2rem' }}
          />
          <span style={{ fontSize: '0.95rem', fontWeight: 500 }}>Set a low-level warning</span>
        </label>
      </div>

      {warnEnabled && (
        <div style={{ marginBottom: tokens.space.lg }}>
          <NumberField
            label="Warn below"
            unit="%"
            value={warnThreshold}
            onChange={setWarnThreshold}
            onValidityChange={validity('low_level_warning_threshold')}
            min={0}
            max={100}
            help="Reported as a warning. It does not stop the machine doing anything."
          />
        </div>
      )}

      {warningUnreachable && (
        <div
          style={{
            fontSize: '0.85rem',
            color: tokens.color.inkMuted,
            marginBottom: tokens.space.md,
          }}
        >
          The warning is at or below the empty threshold, so it would never be reached — the
          interlock refuses first. Raise it above {emptyThreshold}%.
        </div>
      )}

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
        <Button variant="primary" onClick={handleSave} disabled={invalid || warningUnreachable}>
          Save changes
        </Button>
      </div>
    </div>
  );
};
