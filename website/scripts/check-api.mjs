// Checks every java, python and cpp code fence under src/content/docs against the
// matching binding source. Member calls, static receiver types, imports, includes
// and tempo:: segments must each name something that exists. It matches names,
// not signatures, and cannot tell a Tempo call from a WPILib or robot-code call:
// those names go in EXTERNAL and EXTERNAL_TYPES, and each entry disables the
// check for that name.
//
//   node scripts/check-api.mjs [repository-root] [website-root]
import { readFileSync, readdirSync, statSync, existsSync } from 'node:fs';
import { join, relative } from 'node:path';
import { fileURLToPath } from 'node:url';

const CORE = process.argv[2] ?? fileURLToPath(new URL('../../', import.meta.url));
const DOCS = process.argv[3] ?? fileURLToPath(new URL('../', import.meta.url));

// Read only the outer calls of a Composer expression; a nested Zone.named
// or a command's named call belongs to that argument's own API.
function composerCalls(code, from) {
  const calls = [];
  let at = from;
  while (at < code.length) {
    const call = code.slice(at).match(/^\s*(?:\.|::)\s*(\w+)\s*\(/);
    if (!call) break;
    calls.push(call[1]);
    at += call[0].length;
    let depth = 1;
    while (at < code.length && depth > 0) {
      const ch = code[at++];
      if (ch === '"' || ch === "'") {
        while (at < code.length) {
          const next = code[at++];
          if (next === '\\') at++;
          else if (next === ch) break;
        }
      } else if (ch === '(') depth++;
      else if (ch === ')') depth--;
    }
  }
  return calls;
}

function walk(dir, exts, out = []) {
  if (!existsSync(dir)) return out;
  for (const e of readdirSync(dir)) {
    const p = join(dir, e);
    if (statSync(p).isDirectory()) walk(p, exts, out);
    else if (exts.some((x) => p.endsWith(x))) out.push(p);
  }
  return out;
}

// Each binding tree is read once; every name set below derives from these.
function readTree(dirs, exts) {
  return dirs.flatMap((d) => walk(join(CORE, d), exts).map((path) => ({ path, src: readFileSync(path, 'utf8') })));
}

function collect(files, patterns, into = new Set()) {
  for (const { src } of files) {
    for (const re of patterns) {
      for (const m of src.matchAll(re)) into.add(m[1]);
    }
  }
  return into;
}

const javaFiles = readTree(['java/src/main/java'], ['.java']);
const pythonFiles = readTree(['python/tempo'], ['.py']);
const cppFiles = readTree(['cpp/include', 'cpp/src'], ['.h', '.cpp']);
const cppHeaders = cppFiles.filter(({ path }) => path.endsWith('.h'));

const java = collect(javaFiles, [
  /\b(?:public|protected)\s+[\w.<>\[\],? ]+\s+(\w+)\s*\(/g,
  // interface members are implicitly public and carry no modifier
  /^\s*(?:static\s+|default\s+)?[\w.<>\[\],?]+\s+(\w+)\s*\([^)]*\)\s*[;{]/gm,
]);
// record components become accessors
for (const { src } of javaFiles) {
  for (const m of src.matchAll(/record\s+\w+\s*\(([\s\S]*?)\)\s*\{/g)) {
    for (const part of m[1].split(',')) {
      const t = part.trim().split(/\s+/).pop();
      if (t && /^\w+$/.test(t)) java.add(t);
    }
  }
}

const python = collect(pythonFiles, [
  /\bdef\s+(\w+)\s*\(/g,
  /^\s{4}(\w+)\s*:\s*\w/gm, // dataclass fields
  /^\s*self\.(\w+)\s*[:=]/gm, // instance attributes, callable ones are invoked as .name(
]);

// call-shaped C++ identifiers; this checks names, not signatures or visibility.
const cpp = collect(cppFiles, [/\b(\w+)\s*\(/g]);

const sets = { java, python, cpp };

// Declared type names, per binding. The member check sees only .deg( in
// Rotations.deg(90), so any class with a deg method can satisfy it.
const TYPE_DECL = /\b(?:public\s+|final\s+|abstract\s+|static\s+)*(?:class|interface|enum|record|@interface)\s+(\w+)/g;
const javaTypes = collect(javaFiles, [TYPE_DECL]);

// Python: exported symbols (classes, and the module aliases re-exported from
// __init__), plus every module name, so `Angles.deg(...)` and `tempo.angles` both check.
const pythonTypes = collect(pythonFiles, [/^\s*class\s+(\w+)/gm]);
const pythonModules = new Set();
for (const { path, src } of pythonFiles) {
  // `from . import angles as Angles` / `from .alliance import Alliance`
  for (const m of src.matchAll(/^\s*from\s+\.[\w.]*\s+import\s+(.+)$/gm)) {
    for (const part of m[1].replace(/[()]/g, '').split(',')) {
      const alias = part.trim().split(/\s+as\s+/).pop().trim();
      if (/^\w+$/.test(alias)) pythonTypes.add(alias);
    }
  }
  const rel = path.slice(join(CORE, 'python').length + 1).replace(/\.py$/, '');
  pythonModules.add(rel.replace(/\//g, '.').replace(/\.__init__$/, ''));
}

// C++: namespaces and declared types, both reachable as a `tempo::<segment>::` step.
const cppSegments = collect(cppHeaders, [/\b(?:class|struct|enum\s+class|enum)\s+(\w+)/g]);
for (const { src } of cppHeaders) {
  for (const m of src.matchAll(/\bnamespace\s+([\w:]+)\s*\{/g)) {
    for (const seg of m[1].split('::')) cppSegments.add(seg);
  }
}

// types that belong to WPILib, the language, or the user's own robot code.
// Keep ambiguous names such as `Rotations` qualified (`Units.Rotations`) so
// missing Tempo types fail.
const EXTERNAL_TYPES = new Set(`
Math System String Integer Double Boolean List Map Set Arrays Optional Objects Duration
Thread Path Files Paths Threads
Rotation2d Translation2d Pose2d Transform2d Twist2d ChassisSpeeds SwerveModuleState
Units Commands Command CommandScheduler Coroutine Mechanism SubsystemBase Trigger RobotBase TimedRobot
DriverStation DriverStationSim DS SmartDashboard Shuffleboard NetworkTableInstance Logger
Timer RobotController Filesystem Preferences SendableChooser Selectable Tunables Alert Elastic
DCMotor SwerveDriveKinematics DifferentialDriveKinematics PIDController ProfiledPIDController
HAL SimHooks DogLog Epilogue AutoLogOutput Robot RobotContainer RobotState Drivetrain
Superstructure Constants FieldConstants TunerConstants AutoRoutines Reef CONFIG
DataLogManager StructLogEntry StructArrayLogEntry Telemetry
`.trim().split(/\s+/));

// WPILib's `edu.wpi.first.units.Units` statics, used as `Seconds.of(1.5)`.
for (const u of `
Degrees Radians Meters Inches Feet Centimeters Millimeters
MetersPerSecond MetersPerSecondPerSecond RadiansPerSecond RadiansPerSecondPerSecond RotationsPerSecond
DegreesPerSecond Seconds Milliseconds Microseconds Minutes Hertz Hz
Amps Volts Watts Newtons NewtonMeters Kilograms Pounds Ounces KilogramSquareMeters
`.trim().split(/\s+/)) EXTERNAL_TYPES.add(u);

const typeSets = { java: javaTypes, python: pythonTypes, cpp: cppSegments };

// calls that belong to WPILib, the language, or the user's own robot code
const EXTERNAL = new Set(`
withTimeout with_timeout WithTimeout waitSeconds getPose get_pose GetPose runVelocity run_velocity intakeCommand
getX getY getFPGATimestamp getTimestamp putString putNumber PutNumber recordOutput record
toWheelSpeeds ToWheelSpeeds setLeftVelocity setRightVelocity SetLeftVelocity SetRightVelocity
set_front_left_velocity set_front_right_velocity set_back_left_velocity set_back_right_velocity
hasPiece has_piece HasPiece isStalled is_stalled IsStalled onTarget on_target OnTarget
calculate Calculate hypot cos sin get of in
getKrakenX60Foc krakenX60FOC getKrakenX60 krakenX60 withReduction with_reduction getModuleTranslations
meters value X toString str
LogPose LogNumber LogPoses
a A rightBumper RightBumper whileTrue WhileTrue nearestBranch nearest_branch NearestBranch intake
isShooting is_shooting IsShooting shootCommand shoot_command ShootCommand idleCommand idle_command IdleCommand
spinUpCommand spin_up_command SpinUpCommand solidCommand solid_command SolidCommand
setGoal set_goal SetGoal AtGoal Shoot RunVelocity ResetPose GetRobotRelativeSpeeds Instance getInstance get_instance getAsBoolean Get
reefTarget reef_target ReefTarget getTargetAngle target_angle TargetAngleRad
scoreL4 score_l4 ScoreL4 intake_command IntakeCommand stow Stow putData tempoConfig tempo_config
setCurrentThreadPriority
setDefaultOption SetDefaultOption addOption AddOption addDefault SendableChooser add_default Selectable from_degrees
getState get_state GetState
getSelected GetSelected
getDefault getStructArrayTopic subscribe getDoubleTopic getEntry GetEntry
getStructTopic getStringTopic getBooleanTopic publish computeIfAbsent startsWith startswith starts_with
GetDoubleTopic GetStringTopic GetBooleanTopic Publish Set Append append getLog log addStructSchema packArray
putNumberArray putBoolean getRotation getDegrees getRadians Y degrees Degrees Translation Distance
recover Recover recoverIfReady recover_if_ready unstick
prepareL4 prepare_l4 PrepareL4 deploy Deploy visionAlign vision_align VisionAlign release Release
aimAssist aim_assist AimAssist isFull isEmpty
spinUp spin_up shoot poses Poses
fromDegrees toRadians radians inchesToMeters lbsToKilograms degreesToRadians getDeployDirectory
either print println sleep size read_csv plot legend axis show PrintCommand
reportError setAllianceStationId notifyNewData getTranslation getDistance getBatteryVoltage
tempo_replanner_is_complete
executing await whenCanceled yield noRequirements fork scheduler isScheduledOrRunning awaitAny andThen
desaturate Desaturate
`.trim().split(/\s+/));

// Resolve Java imports by removing trailing name segments until a .java file
// is found. Trailing segments can name nested types or static members.
function javaImportResolves(fqn) {
  const parts = fqn.split('.');
  for (let end = parts.length; end > 0; end--) {
    const file = join(CORE, 'java/src/main/java', parts.slice(0, end).join('/') + '.java');
    if (existsSync(file)) {
      // any trailing segments must be declared inside that file (nested type / static member).
      const src = readFileSync(file, 'utf8');
      return parts.slice(end).every((seg) => new RegExp(`\\b${seg}\\b`).test(src));
    }
  }
  return false;
}

let issues = 0;
const report = (f, lang, what) => {
  console.log(`${relative(DOCS, f)}  [${lang}]  ${what}`);
  issues++;
};

// C++ reaches members through `.` and `->`; the other bindings only through `.`.
const MEMBER_CALL = { java: /\.(\w+)\s*\(/g, python: /\.(\w+)\s*\(/g, cpp: /(?:\.|->)(\w+)\s*\(/g };

for (const f of walk(join(DOCS, 'src/content/docs'), ['.mdx', '.md'])) {
  const src = readFileSync(f, 'utf8');
  for (const m of src.matchAll(/```(java|python|cpp)\n([\s\S]*?)```/g)) {
    const [, lang, code] = m;
    const known = sets[lang];
    const knownTypes = typeSets[lang];
    const seen = new Set();

    for (const composer of code.matchAll(/\b(?:Composer(?=\s*(?:\.|::)\s*(?:named|startAt|start_at)\s*\()|Tempo(?=\s*(?:\.|::)\s*to\s*\())/g)) {
      if (composerCalls(code, composer.index + composer[0].length).slice(1).includes('named')) {
        const factory = lang === 'cpp' ? 'Composer::named("Taxi")' : 'Composer.named("Taxi")';
        const start = composer[0] === 'Tempo' ? 'to(TARGET)' : lang === 'java' ? 'startAt(START)' : 'start_at(START)';
        const replacement = `${factory}.${start}`;
        report(f, lang, `.named(...) must precede the start: ${replacement}`);
      }
    }

    // 1. member calls
    for (const c of code.matchAll(MEMBER_CALL[lang])) {
      const name = c[1];
      if (/^\d/.test(name)) continue; // `1.5708(` etc: a decimal, not a call
      if (seen.has(name) || EXTERNAL.has(name) || known.has(name)) continue;
      seen.add(name);
      report(f, lang, `.${name}(`);
    }

    // 2. static receivers: `Type.member(` catches a class that moved or split.
    // horizontal whitespace only: a trailing `// FAST` comment must not bind to the
    // `.to(...)` that opens the next line.
    for (const c of code.matchAll(/(?:^|[^\w.:])([A-Z]\w*)[ \t]*\.[ \t]*\w+\s*\(/gm)) {
      const type = c[1];
      const key = `T:${type}`;
      if (seen.has(key) || EXTERNAL_TYPES.has(type) || knownTypes.has(type)) continue;
      seen.add(key);
      report(f, lang, `${type}.  (no such type in the ${lang} binding)`);
    }

    // 3. imports / includes / module paths
    if (lang === 'java') {
      for (const c of code.matchAll(/^\s*import\s+(?:static\s+)?([\w.]+)\s*;/gm)) {
        const fqn = c[1];
        if (!fqn.startsWith('com.tempo.')) continue; // Check Tempo imports only.
        if (seen.has(fqn) || javaImportResolves(fqn)) continue;
        seen.add(fqn);
        report(f, lang, `import ${fqn};  (no such java source)`);
      }
    }
    if (lang === 'python') {
      for (const c of code.matchAll(/^\s*(?:from\s+(tempo(?:\.[\w.]+)?)\s+import|import\s+(tempo(?:\.[\w.]+)?))/gm)) {
        const mod = c[1] ?? c[2];
        if (seen.has(mod) || pythonModules.has(mod)) continue;
        seen.add(mod);
        report(f, lang, `${mod}  (no such python module)`);
      }
    }
    if (lang === 'cpp') {
      for (const c of code.matchAll(/#include\s*[<"]([^>"]+)[>"]/g)) {
        const inc = c[1];
        if (!inc.startsWith('tempo/')) continue;
        if (seen.has(inc) || existsSync(join(CORE, 'cpp/include', inc))) continue;
        seen.add(inc);
        report(f, lang, `#include <${inc}>  (no such header)`);
      }
      // 4. `tempo::seg`: the segment right under the tempo namespace must be a real
      // nested namespace or type. (Deeper segments are enum constants as often as they
      // are callables, so only the called ones are checked, just below.)
      for (const c of code.matchAll(/\btempo::(\w+)(\s*\()?/g)) {
        const seg = c[1];
        const key = `N:${seg}`;
        if (seen.has(key)) continue;
        // `tempo::speed_of(...)` is a free function, not a namespace step.
        const pool = c[2] ? cpp : cppSegments;
        if (pool.has(seg) || EXTERNAL_TYPES.has(seg)) continue;
        seen.add(key);
        report(f, lang, `tempo::${seg}  (no such namespace, type, or free function)`);
      }
      for (const c of code.matchAll(/\btempo::\w+::(\w+)\s*\(/g)) {
        const fn = c[1];
        const key = `F:${fn}`;
        if (seen.has(key) || cpp.has(fn) || EXTERNAL.has(fn)) continue;
        seen.add(key);
        report(f, lang, `tempo::...::${fn}(  (no such free function or member)`);
      }
    }
  }
}
if (issues) {
  console.log(`\n${issues} unknown name(s): each is a dead API or a missing EXTERNAL entry`);
  process.exitCode = 1;
} else {
  console.log('\nOK: every fence call, type, import, and include resolves');
}
