# Examples

Pick a project for the robot's drivetrain, language and WPILib version.
Each link opens a complete project. The alphas and beta 1 are for WPILib 2027.

These projects use the REBUILT 2026 field. The
[first auto walkthrough](https://docs.tempofrc.com/getting-started/first-auto/)
uses the REEFSCAPE 2025 game pack.

To see the robot move in simulation, try CTRE swerve. Its **Auto Mode**
chooser has **Drive forward** and **Example path**. The REV MAXSwerve and
WPILib mecanum examples send drive commands but don't simulate the drivetrain.

| Template | Java | C++ | Python |
| --- | --- | --- | --- |
| CTRE Phoenix 6 swerve (Tuner X) | [2026](java/2026/ctre_swerve/), [alpha-6](java/2027/alpha6/ctre_swerve/), [alpha-7](java/2027/alpha7/ctre_swerve/) | [2026](cpp/2026/ctre_swerve/), [alpha-6](cpp/2027/alpha6/ctre_swerve/), [alpha-7](cpp/2027/alpha7/ctre_swerve/) | [2026](python/2026/ctre_swerve/), [alpha-6](python/2027/alpha6/ctre_swerve/), [alpha-7](python/2027/alpha7/ctre_swerve/) |
| AdvantageKit TalonFX swerve | [2026](java/2026/akit_talonfx_swerve/) | - | - |
| AdvantageKit Spark swerve | [2026](java/2026/akit_spark_swerve/) | - | - |
| AdvantageKit differential drive | [2026](java/2026/akit_diff/) | - | - |
| REV MAXSwerve | [2026](java/2026/rev_maxswerve/) | [2026](cpp/2026/rev_maxswerve/), [alpha-6](cpp/2027/alpha6/rev_maxswerve/) | [2026](python/2026/rev_maxswerve/), [alpha-8](python/2027/alpha8/rev_maxswerve/) |
| YAGSL swerve | [2026](java/2026/yagsl_swerve/), [alpha-7](java/2027/alpha7/yagsl_swerve/) | - | - |
| WPILib mecanum | [2026](java/2026/wpilib_mecanum/), [alpha-6](java/2027/alpha6/wpilib_mecanum/), [alpha-7](java/2027/alpha7/wpilib_mecanum/), [alpha-8](java/2027/alpha8/wpilib_mecanum/), [beta 1](java/2027/beta1/wpilib_mecanum/) | [2026](cpp/2026/wpilib_mecanum/), [alpha-6](cpp/2027/alpha6/wpilib_mecanum/), [alpha-7](cpp/2027/alpha7/wpilib_mecanum/), [alpha-8](cpp/2027/alpha8/wpilib_mecanum/), [beta 1](cpp/2027/beta1/wpilib_mecanum/) | [2026](python/2026/wpilib_mecanum/), [alpha-6](python/2027/alpha6/wpilib_mecanum/), [alpha-7](python/2027/alpha7/wpilib_mecanum/), [alpha-8](python/2027/alpha8/wpilib_mecanum/), [beta 1](python/2027/beta1/wpilib_mecanum/) |
| WPILib differential drive | [2026](java/2026/wpilib_tank/), [alpha-6](java/2027/alpha6/wpilib_tank/), [alpha-7](java/2027/alpha7/wpilib_tank/), [alpha-8](java/2027/alpha8/wpilib_tank/), [beta 1](java/2027/beta1/wpilib_tank/) | [2026](cpp/2026/wpilib_tank/), [alpha-6](cpp/2027/alpha6/wpilib_tank/), [alpha-7](cpp/2027/alpha7/wpilib_tank/), [alpha-8](cpp/2027/alpha8/wpilib_tank/), [beta 1](cpp/2027/beta1/wpilib_tank/) | [2026](python/2026/wpilib_tank/), [alpha-6](python/2027/alpha6/wpilib_tank/), [alpha-7](python/2027/alpha7/wpilib_tank/), [alpha-8](python/2027/alpha8/wpilib_tank/), [beta 1](python/2027/beta1/wpilib_tank/) |

Copy the project folder, open it in WPILib VS Code or a RobotPy environment
and set the team number. Follow **Run it in simulation** in the project's
README. Each `UPSTREAM.md` lists the original template and the files that
changed.

## Tempo version

Java and C++ projects include the Tempo vendordep in `vendordeps/`. Python
projects pin `robotpy-tempo` in `pyproject.toml`. Both track the current
Tempo release.

## License

Each project keeps its template's license files. The Tempo code added to a
project is under Tempo's license, [MIT](../LICENSE-MIT) or
[Apache 2.0](../LICENSE-APACHE).
