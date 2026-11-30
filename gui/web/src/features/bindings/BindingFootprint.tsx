import { useMeasurements } from "../../units/useMeasurements";
import { parse } from "../../canvas/robot/robotArt";
import { parseLengthInput } from "../../units/measurements";
import { useRobotStore, type RobotExtensionCfg } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { RobotDiagram } from "../robot/RobotDiagram";
import "./bindingFootprint.css";

export function BindingFootprint({ extension, label }: { extension: RobotExtensionCfg; label: string }) {
  const measure = useMeasurements();
  const config = useRobotStore((state) => state.config);
  const team = useSettingsStore((state) => state.team);
  const robot = parse(config);
  const length = robot.driveLenM + robot.bumper.front + robot.bumper.back + extension.frontM + extension.backM;
  const width = robot.driveWidM + robot.bumper.left + robot.bumper.right + extension.leftM + extension.rightM;
  const rawDimensions = [config.drivetrain.length, config.drivetrain.width, config.bumper.front, config.bumper.back, config.bumper.left, config.bumper.right];
  const valid = rawDimensions.every((value) => parseLengthInput(value, "m") !== null)
    && [robot.driveLenM, robot.driveWidM, length, width].every((value) => Number.isFinite(value) && value > 0)
    && [robot.bumper.front, robot.bumper.back, robot.bumper.left, robot.bumper.right,
      extension.frontM, extension.backM, extension.leftM, extension.rightM].every((value) => Number.isFinite(value) && value >= 0);
  return <section className="binding-footprint" aria-label="Robot footprint preview">
    <h3 title="Top view of the configured robot with the selected extra space beyond its bumpers. This is a planning footprint, not a model of the mechanism.">Footprint</h3>
    {valid ? <>
      <div className="binding-footprint__canvas" role="img" aria-label={`${label} footprint preview`}>
        <RobotDiagram cfg={config} sel="" team={team} onPick={() => {}} extension={extension} readOnly />
        <span className="binding-footprint__front" aria-hidden="true">Front</span>
        <span className="binding-footprint__back" aria-hidden="true">Back</span>
        <span className="binding-footprint__left" aria-hidden="true">Left</span>
        <span className="binding-footprint__right" aria-hidden="true">Right</span>
      </div>
      <dl className="binding-footprint__dimensions">
        <div className="binding-detail__row"><dt>Total length</dt><dd>{measure.format(length, "m", 3, true)}</dd></div>
        <div className="binding-detail__row"><dt>Total width</dt><dd>{measure.format(width, "m", 3, true)}</dd></div>
      </dl>
    </> : <div className="binding-library__issues">Set valid robot dimensions in Robot Configuration to show the footprint.</div>}
  </section>;
}
