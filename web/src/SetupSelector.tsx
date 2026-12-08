export function SetupSelector({ value, disabled, onChange }: {
  value: string;
  disabled: boolean;
  onChange: (direction: string) => void;
}) {
  return (
    <label className="setupSelector">装夹方向（STEP 坐标）
      <select value={value} disabled={disabled} onChange={e => onChange(e.target.value)}>
        {["+Z", "-Z", "+X", "-X", "+Y", "-Y"].map(d => <option key={d}>{d}</option>)}
      </select>
    </label>
  );
}
