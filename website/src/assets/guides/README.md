# GUI guide screenshots

Screenshots for the pages about Tempo's GUI. The editor ones come from the editor dev
server in a fresh browser context. They're 1360 x 880 CSS pixels at a
device-pixel ratio of 2. The workspace holds only example data on REBUILT 2026:
the paths Over the trench and Back to the hub and the auto Two piece.

The Code screenshot is the native desktop app on an off-screen X display of
2720 x 1760 pixels at a GDK scale of 2. It has a robot project named `robot` on
disk, a Java project for WPILib 2026 in package `frc.robot`, and two saved
waypoints.

The Elastic, AdvantageScope and WPILib VS Code images come from the WPILib
2026.2.1 installs with throwaway profiles, at a device-pixel ratio of 2. Their
NetworkTables values come from a local NT4 server that publishes the Auto
chooser and a planned REEFSCAPE route.

`GuideFigure` shows each image with an optional caption and a link to the full
resolution.

| Image | Shows |
| --- | --- |
| `gui-code.png` | The Code screen after a write, with RobotContainer.java selected |
| `gui-field.png` | The Field screen with REBUILT 2026 as the active field |
| `elastic-auto-chooser.png` | Elastic's Auto chooser open on three autos with nothing selected |
| `elastic-center-approach.png` | Elastic's Auto chooser open with Center approach selected |
| `advantagescope-field.png` | AdvantageScope's 2D Field with Tempo/Path as a trajectory and Tempo/Pose as the robot |
| `vscode-command-palette.png` | The command palette with WPILib: Manage Vendor Libraries highlighted |
| `vscode-vendordep-url.png` | The vendor file URL prompt with the Tempo.json URL pasted in |
| `vscode-vendordeps.png` | The Explorer with Tempo.json and WPILibNewCommands.json in vendordeps |

The Introduction's hero image, `../home/editor.png`, is the Paths screen with
the same waypoints as Over the trench in a path named New Path (the name the
editor gives a new path). It's captured at 1080 x 820 CSS pixels and a
device-pixel ratio of 2.

`../concepts/replan-shove.png` shows a simulation. The robot drives from
(2.0, 2.2) to (9.6, 5.6) on the REBUILT 2026 test field at up to 4 m/s, and a
push of 1.2 m lands over four 20 ms loops as the robot passes x = 6.9 m, the
way `rust/core/tests/replanner_shove.rs` pushes its robot. The gold line is the
same run without the push, the white line is the run with it, and the field
elements are the pack's obstacles. It is 960 x 660 CSS pixels at a
device-pixel ratio of 2.

Capture after fonts, field images and planning or parsing have loaded. Leave
out personal project names, filesystem paths and account data.
