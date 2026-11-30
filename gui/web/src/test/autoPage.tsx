// the auto page's Steps section and panel, as AutoBuilder lays them out,
// without the shell or the field: the step graph and bar, then the Properties
// tab for the selection, or the auto's settings while nothing is selected.
import { StepsSection } from "../features/autos/StepsSection";
import { AutoPanel } from "../features/autos/AutoPanel";
import type { AutoError } from "../features/autos/validate";

const NO_ISSUES: readonly AutoError[] = [];

export function AutoPage({ issues = NO_ISSUES, outline = true }: { issues?: readonly AutoError[]; outline?: boolean }) {
  return <>
    {outline && <div data-testid="editor-footer"><StepsSection blocked={false} /></div>}
    <aside data-testid="editor-panel"><AutoPanel issues={issues} editedStep={null} onFinishEditing={() => undefined} /></aside>
  </>;
}
