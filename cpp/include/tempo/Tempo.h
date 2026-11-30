// Tempo C++: umbrella header. Include this from robot code.
//
// Wraps the Rust C ABI (GamePack + Replanner) and provides auto authoring
// (Composer / TempoAuto) and offline simulation (TempoSimulator), matching
// the Java and Python bindings. The optional WPILib adapter (TempoCommand,
// Setlist, Pose) is under tempo/wpi/ and requires a GradleRIO project. The core
// library and tests are compiled locally with MSVC and in Linux and Windows
// CI builds. CTest runs the tests in each environment. See README.md for builds.
#pragma once

#include "tempo/Alliance.h"
#include "tempo/Auto.h"
#include "tempo/Composer.h"
#include "tempo/Setlist.h"
#include "tempo/Distances.h"
#include "tempo/Field.h"
#include "tempo/Hooks.h"
#include "tempo/Facade.h"
#include "tempo/Control.h"
#include "tempo/GamePack.h"
#include "tempo/Condition.h"
#include "tempo/Junction.h"
#include "tempo/KeepIn.h"
#include "tempo/Mirroring.h"
#include "tempo/Region.h"
#include "tempo/Speed.h"
#include "tempo/Bias.h"
#include "tempo/Replanner.h"
#include "tempo/Angles.h"
#include "tempo/Rates.h"
#include "tempo/detail/HeadingSpec.h"
#include "tempo/TempoAuto.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoCalibration.h"
#include "tempo/TempoCalibrationResult.h"
#include "tempo/TempoConfig.h"
#include "tempo/BumperConfigs.h"
#include "tempo/LimitsConfigs.h"
#include "tempo/MeasuredConfigs.h"
#include "tempo/MecanumConfigs.h"
#include "tempo/ModuleConfigs.h"
#include "tempo/PlanningConfigs.h"
#include "tempo/ReplanningConfigs.h"
#include "tempo/TankConfigs.h"
#include "tempo/TerrainConfigs.h"
#include "tempo/WheelTread.h"
#include "tempo/Types.h"
#include "tempo/sim/SimRun.h"
#include "tempo/sim/TempoSimulator.h"
