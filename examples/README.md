# Examples

Robot projects copied from public templates, with Tempo added. Each folder is
a complete project. Copy it, open it in WPILib VS Code or a RobotPy
environment, and set the team number.

Projects are under `<language>/<year>/<project>`, and 2027 projects are under
`<language>/2027/<alpha>/<project>` for the WPILib alpha they build with.

| Project | Base | Java | C++ | Python |
| --- | --- | --- | --- | --- |
| `ctre_swerve` | CTRE Phoenix 6 swerve project (Tuner X) | 2026, alpha 6, alpha 7 | 2026, alpha 6, alpha 7 | 2026, alpha 6, alpha 7 |
| `akit_talonfx_swerve` | AdvantageKit TalonFX swerve template | 2026 | | |
| `akit_spark_swerve` | AdvantageKit Spark swerve template | 2026 | | |
| `akit_diff` | AdvantageKit differential drive template | 2026 | | |
| `rev_maxswerve` | REV MAXSwerve template (RobotPy's port in Python) | 2026 | 2026, alpha 6 | 2026, alpha 8 |
| `yagsl_swerve` | YAGSL example drivebase | 2026, alpha 7 | | |
| `wpilib_mecanum` | WPILib command template with a mecanum drive example | 2026, alpha 6, 7, 8 | 2026, alpha 6, 7, 8 | 2026, alpha 6, 7, 8 |
| `wpilib_tank` | WPILib command template with a differential drive example | 2026, alpha 6, 7, 8 | 2026, alpha 6, 7, 8 | 2026, alpha 6, 7, 8 |

Each project's README says what Tempo adds and where, and its `UPSTREAM.md`
names the source commit and every file that changed. Some templates don't
simulate their drivetrain, so in simulation Tempo plans and commands the route
but the robot stays at its start. Those READMEs say so.

A 2027 alpha gets a project once its template is published for that alpha.

## Tempo version

Java and C++ projects carry the Tempo vendordep in `vendordeps/`, and Python
projects pin `robotpy-tempo` in `pyproject.toml`. Both name the current Tempo
release, and each release moves them.

## License

Each project keeps its template's license files. The Tempo code added to a
project is under Tempo's license, [MIT](../LICENSE-MIT) or
[Apache 2.0](../LICENSE-APACHE).
