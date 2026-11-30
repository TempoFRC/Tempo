// The practice robot project of the "Connect the robot project" lesson: a copy
// of the WPILib command-based Java template plus a drivetrain subsystem,
// created by the desktop shell in a fresh folder under its cache directory and
// deleted when the lesson ends. Lesson checks read its files through
// `practiceProject`, which holds what the files contained at the last read.
import { createStore } from "zustand/vanilla";
import { invoke } from "../platform/tauriBridge";
import { currentPracticeFolder, setPracticeFolder } from "../workspace/activity";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { useReadBackStore } from "../features/robotCode/readBack";
import { removePreference } from "../workspace/preferences";
import { folderSeparator } from "../features/robotCode/robotFolder";

export const ROBOT_PROJECT_LESSON = "robot-project";
export const PRACTICE_ROBOT = "PracticeRobot";
/** Robot Code keeps these in practice preferences; they describe files that outlive a step's Back. */
export const PROJECT_PREFERENCES = ["tempo.robotCodeWrites.v1", "tempo.codeSync.v2", "tempo.codeSync.v3", "tempo.codeSync.notices.v1",
  "tempo.codeActivity.v1"];


const java = (path: string, body: string) => ({ path: `${PRACTICE_ROBOT}/src/main/java/frc/robot/${path}`, contents: body });

/** The WPILib 2026 command-based Java template, with a drivetrain the robot code can drive. */
export const PRACTICE_TEMPLATE: readonly { path: string; contents: string }[] = [
  { path: `${PRACTICE_ROBOT}/.wpilib/wpilib_preferences.json`, contents: `{
  "enableCppIntellisense": false,
  "currentLanguage": "java",
  "projectYear": "2026",
  "teamNumber": 0
}
` },
  { path: `${PRACTICE_ROBOT}/settings.gradle`, contents: `import org.gradle.internal.os.OperatingSystem

pluginManagement {
    repositories {
        mavenLocal()
        gradlePluginPortal()
        String frcYear = '2026'
        File frcHome
        if (OperatingSystem.current().isWindows()) {
            String publicFolder = System.getenv('PUBLIC')
            if (publicFolder == null) {
                publicFolder = "C:\\\\Users\\\\Public"
            }
            frcHome = new File(new File(publicFolder, "wpilib"), frcYear)
        } else {
            frcHome = new File(new File(System.getProperty("user.home"), "wpilib"), frcYear)
        }
        maven {
            name = 'frcHome'
            url = new File(frcHome, 'maven')
        }
    }
}
` },
  { path: `${PRACTICE_ROBOT}/build.gradle`, contents: `plugins {
    id "java"
    id "edu.wpi.first.GradleRIO" version "2026.2.1"
}

java {
    sourceCompatibility = JavaVersion.VERSION_17
    targetCompatibility = JavaVersion.VERSION_17
}

def ROBOT_MAIN_CLASS = "frc.robot.Main"

deploy {
    targets {
        roborio(getTargetTypeClass('RoboRIO')) {
            team = project.frc.getTeamNumber()
            debug = project.frc.getDebugOrDefault(false)

            artifacts {
                frcJava(getArtifactTypeClass('FRCJavaArtifact')) {
                }

                frcStaticFileDeploy(getArtifactTypeClass('FileTreeArtifact')) {
                    files = project.fileTree('src/main/deploy')
                    directory = '/home/lvuser/deploy'
                    deleteOldFiles = false
                }
            }
        }
    }
}

def deployArtifact = deploy.targets.roborio.artifacts.frcJava

wpi.java.debugJni = false

def includeDesktopSupport = false

dependencies {
    annotationProcessor wpi.java.deps.wpilibAnnotations()
    implementation wpi.java.deps.wpilib()
    implementation wpi.java.vendor.java()

    roborioDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.roborio)
    roborioDebug wpi.java.vendor.jniDebug(wpi.platforms.roborio)

    roborioRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.roborio)
    roborioRelease wpi.java.vendor.jniRelease(wpi.platforms.roborio)

    nativeDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.desktop)
    nativeDebug wpi.java.vendor.jniDebug(wpi.platforms.desktop)
    simulationDebug wpi.sim.enableDebug()

    nativeRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.desktop)
    nativeRelease wpi.java.vendor.jniRelease(wpi.platforms.desktop)
    simulationRelease wpi.sim.enableRelease()
}

wpi.sim.addGui().defaultEnabled = true
wpi.sim.addDriverstation()

jar {
    from { configurations.runtimeClasspath.collect { it.isDirectory() ? it : zipTree(it) } }
    from sourceSets.main.allSource
    manifest edu.wpi.first.gradlerio.GradleRIOPlugin.javaManifest(ROBOT_MAIN_CLASS)
    duplicatesStrategy = DuplicatesStrategy.INCLUDE
}

deployArtifact.jarTask = jar
wpi.java.configureExecutableTasks(jar)
wpi.java.configureTestTasks(test)
` },
  { path: `${PRACTICE_ROBOT}/src/main/deploy/example.txt`, contents: `Files placed in this directory will be deployed to the RoboRIO into the
'deploy' directory in the home folder. Use the 'Filesystem.getDeployDirectory' wpilib function
to get a proper path relative to the deploy directory.
` },
  java("Main.java", `package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
`),
  java("Robot.java", `package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  public Robot() {
    m_robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
`),
  java("Constants.java", `package frc.robot;

public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
}
`),
  java("RobotContainer.java", `package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
  private final Drivetrain m_drivetrain = new Drivetrain();
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));

    m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());
  }

  public Command getAutonomousCommand() {
    return Autos.exampleAuto(m_exampleSubsystem);
  }
}
`),
  java("Drivetrain.java", `package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  private Pose2d m_pose = new Pose2d();
  private ChassisSpeeds m_speeds = new ChassisSpeeds();

  public Drivetrain() {
    // Motors, gyro and pose estimator are created here.
  }

  public Pose2d getPose() {
    return m_pose;
  }

  public void resetPose(Pose2d pose) {
    m_pose = pose;
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    return m_speeds;
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    // Speeds go to the swerve modules here.
    m_speeds = speeds;
  }
}
`),
  java("commands/Autos.java", `package frc.robot.commands;

import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public final class Autos {
  public static Command exampleAuto(ExampleSubsystem subsystem) {
    return Commands.sequence(subsystem.exampleMethodCommand(), new ExampleCommand(subsystem));
  }

  private Autos() {
    throw new UnsupportedOperationException("This is a utility class!");
  }
}
`),
  java("commands/ExampleCommand.java", `package frc.robot.commands;

import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class ExampleCommand extends Command {
  private final ExampleSubsystem m_subsystem;

  public ExampleCommand(ExampleSubsystem subsystem) {
    m_subsystem = subsystem;
    addRequirements(subsystem);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
`),
  java("subsystems/ExampleSubsystem.java", `package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ExampleSubsystem extends SubsystemBase {
  public ExampleSubsystem() {}

  public Command exampleMethodCommand() {
    return runOnce(() -> {});
  }

  public boolean exampleCondition() {
    return false;
  }
}
`),
];

export interface PracticeProjectState {
  /** the practice folder the shell created; null before it exists or after it is removed. */
  folder: string | null;
  /** the Java sources under the folder, by path relative to it with `/` separators, as last read. */
  files: Readonly<Record<string, string>>;
  /** src/main/deploy/tempo/game.toml in the practice robot project, as last read. */
  deployPack: string | null;
  /** whether `files` holds a completed read of the current folder. */
  read: boolean;
  error: string | null;
}
const EMPTY: PracticeProjectState = { folder: null, files: {}, deployPack: null, read: false, error: null };
export const practiceProject = createStore<PracticeProjectState>(() => EMPTY);

const join = (folder: string, ...parts: string[]) => [folder.replace(/[\\/]+$/, ""), ...parts].join(folderSeparator(folder));

/** The robot project folder and its Java source folder, the code folder the lesson resolves to. */
export function practicePaths(folder: string) {
  const project = join(folder, PRACTICE_ROBOT);
  return { project, robot: join(project, "src", "main", "java") };
}

/** A file of the practice robot project's code folder, as a path relative to the practice folder with `/` separators. */
export const practiceCodeFile = (path: string) => `${PRACTICE_ROBOT}/src/main/java/${path}`;
/** A file of the template's `frc.robot` package, relative to the practice folder. */
export const practiceFile = (relative: string) => practiceCodeFile(`frc/robot/${relative}`);
export const PRACTICE_DEPLOY_PACK = `${PRACTICE_ROBOT}/src/main/deploy/tempo/game.toml`;

let pending: Promise<void> | null = null;
let reading = false;
let live = false;

/** Whether a practice project exists or is being created for the running lesson. */
export const practiceProjectLive = () => live;

/** Creates the practice project unless one already exists in this frame. */
export function startPracticeProject(fresh = false): Promise<void> {
  if (!fresh && live) return pending ?? Promise.resolve();
  live = true;
  const previous = pending ?? Promise.resolve();
  pending = previous.catch(() => {}).then(async () => {
    forgetPracticeConnections();
    setPracticeFolder(null);
    practiceProject.setState(EMPTY, true);
    try {
      const folder = await invoke<string>("create_practice_project", { files: PRACTICE_TEMPLATE });
      setPracticeFolder(folder);
      practiceProject.setState({ ...EMPTY, folder }, true);
      await readPracticeProject();
    } catch (error) {
      practiceProject.setState({ ...EMPTY, error: error instanceof Error ? error.message : String(error) }, true);
    }
  });
  return pending;
}

/** Locks robot files again and deletes the practice project. */
export function endPracticeProject(): Promise<void> {
  if (!live && !currentPracticeFolder()) return pending ?? Promise.resolve();
  live = false;
  const previous = pending ?? Promise.resolve();
  pending = previous.catch(() => {}).then(async () => {
    const had = currentPracticeFolder() !== null || practiceProject.getState().folder !== null;
    forgetPracticeConnections();
    setPracticeFolder(null);
    practiceProject.setState(EMPTY, true);
    if (had) await invoke("remove_practice_project").catch(() => {});
  });
  return pending;
}

/** Live update, write records and read-back reports of a practice project end with it. */
function forgetPracticeConnections(): void {
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.getState().clear();
  for (const key of PROJECT_PREFERENCES) removePreference(key);
}

/** Reads every Java source and the deploy pack of the practice project into `practiceProject`. */
export async function readPracticeProject(): Promise<void> {
  const folder = currentPracticeFolder();
  if (!folder || reading) return;
  reading = true;
  try {
    const listed = await invoke<string[]>("list_code_files", { root: folder, extensions: ["java"] });
    const files: Record<string, string> = {};
    for (const path of listed) files[path] = await invoke<string>("read_code_file", { root: folder, path });
    const deployPack = await invoke<string | null>("read_deploy_pack", { root: practicePaths(folder).project });
    if (currentPracticeFolder() !== folder) return;
    const state = practiceProject.getState();
    const same = state.read && state.deployPack === deployPack && Object.keys(files).length === Object.keys(state.files).length
      && Object.entries(files).every(([path, text]) => state.files[path] === text);
    if (!same || state.error) practiceProject.setState({ folder, files, deployPack, read: true, error: null });
  } catch (error) {
    if (currentPracticeFolder() === folder) practiceProject.setState({ error: error instanceof Error ? error.message : String(error) });
  } finally { reading = false; }
}

/** The folder picker of the lesson: choosing the practice robot project selects its Java source folder. */
export async function pickPracticeFolder(): Promise<string | null> {
  const folder = currentPracticeFolder();
  if (!folder) return null;
  const picked = await invoke<string | null>("pick_practice_folder");
  if (picked === null) return null;
  const { project, robot } = practicePaths(folder);
  const trimmed = picked.replace(/[\\/]+$/, "");
  return trimmed === project ? robot : trimmed;
}

/** Opens a practice source file in the system's editor, as a team member edits robot code. */
export function openPracticeFile(relative: string): Promise<void> {
  return invoke("open_practice_file", { path: relative });
}
