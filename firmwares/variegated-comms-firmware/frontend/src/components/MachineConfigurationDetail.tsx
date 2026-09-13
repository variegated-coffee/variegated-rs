import { Badge, Reading, ReadingGroup } from '@variegated-coffee/ui';
import { Configuration } from '../schemas/schemas';
import { ConfigurationSection, EntityDetailHeader, SettingRow } from './ConfigurationSection';

interface MachineConfigurationDetailProps {
  configuration: Configuration;
  onNavigateToParameter: (category: string) => void;
}

/**
 * The machine-wide settings, which had no detail screen at all.
 *
 * `EntityType` has carried `'machine'` since this panel was three levels deep, but nothing ever
 * navigated to it and `renderLevel2` had no case for it — so the whole struct was visible only
 * as a read-only badge on the dashboard. Everything here was previously unreachable from the
 * browser.
 */
export const MachineConfigurationDetail = ({
  configuration,
  onNavigateToParameter,
}: MachineConfigurationDetailProps) => {
  const machine = configuration.machine_config;

  return (
    <div>
      <EntityDetailHeader name="Machine" index={0} />

      <ConfigurationSection title="Basic settings">
        <ReadingGroup>
          <Reading
            label="Heating element interlock"
            value={machine.heating_element_interlock ? 'Enabled' : 'Disabled'}
          />
          <Reading label="Shot logs kept" value={String(machine.max_shot_logs)} />
        </ReadingGroup>
      </ConfigurationSection>

      <ConfigurationSection title="Water">
        <SettingRow
          title="Empty tank interlock"
          description="Whether an empty supply tank refuses to brew, run a routine or pull hot water"
          onEdit={() => onNavigateToParameter('empty_tank_interlock')}
        />
        <div style={{ marginTop: '0.75rem', display: 'flex', gap: '0.5rem', flexWrap: 'wrap' }}>
          <Badge role={machine.prevent_start_on_empty_tank ? 'ok' : undefined}>
            {machine.prevent_start_on_empty_tank ? 'Guard on' : 'Guard off'}
          </Badge>
          <Badge role={machine.allow_continue_on_empty_tank ? 'ok' : undefined}>
            {machine.allow_continue_on_empty_tank
              ? 'Routines may finish'
              : 'Routines stop'}
          </Badge>
        </div>
      </ConfigurationSection>
    </div>
  );
};
